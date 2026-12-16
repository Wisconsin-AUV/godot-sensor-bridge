extends RefCounted
## Sends frame sets to one TCP client on its own thread, so a slow or stuck client can
## never stall the renderer.
##
## There is one slot for the set being sent and one for the next. offer() overwrites the
## next slot, so a client that can't keep up silently skips sets instead of building a
## backlog. A set that has started sending is always finished, because a half-sent set
## would be useless to a client pairing streams by seq.

## Payloads are fed to the socket in slices this big. Slicing copies, so this bounds the
## extra copying per partial write instead of re-slicing the whole remaining payload.
const CHUNK := 256 * 1024
## A client that accepts no bytes for this long is considered dead.
const STALL_TIMEOUT_MSEC := 5000

var peer: StreamPeerTCP
var address := ""
var alive := true
var sets_sent := 0
var sets_dropped := 0
var bytes_sent := 0

var _thread := Thread.new()
var _mutex := Mutex.new()
var _sem := Semaphore.new()
var _next: Array = []   # [PackedByteArray, ...] header, payload, header, payload, ...
var _has_next := false
var _quit := false


func _init(p_peer: StreamPeerTCP) -> void:
	peer = p_peer
	peer.set_no_delay(true)
	address = "%s:%d" % [peer.get_connected_host(), peer.get_connected_port()]
	_thread.start(_run)


## Called from the main or render thread. Never blocks on the network.
func offer(messages: Array) -> void:
	_mutex.lock()
	if _has_next:
		sets_dropped += 1
	_next = messages
	_has_next = true
	_mutex.unlock()
	_sem.post()


func stop() -> void:
	_mutex.lock()
	_quit = true
	_mutex.unlock()
	_sem.post()
	if _thread.is_started():
		_thread.wait_to_finish()
	peer.disconnect_from_host()
	alive = false


func _should_quit() -> bool:
	_mutex.lock()
	var q := _quit
	_mutex.unlock()
	return q


func _run() -> void:
	while true:
		_sem.wait()
		_mutex.lock()
		if _quit:
			_mutex.unlock()
			break
		if not _has_next:
			_mutex.unlock()
			continue
		var messages := _next
		_next = []
		_has_next = false
		_mutex.unlock()

		if not _send_set(messages):
			break
		sets_sent += 1
	alive = false


func _send_set(messages: Array) -> bool:
	for part: PackedByteArray in messages:
		var off := 0
		while off < part.size():
			var end := mini(off + CHUNK, part.size())
			var chunk: PackedByteArray = part if off == 0 and end == part.size() else part.slice(off, end)
			if not _send_all(chunk):
				return false
			off = end
	return true


func _send_all(data: PackedByteArray) -> bool:
	var stalled_since := -1
	while not data.is_empty():
		if _should_quit():
			return false
		peer.poll()
		if peer.get_status() != StreamPeerTCP.STATUS_CONNECTED:
			return false
		# Clients may send control messages in the future; drain so their side never blocks.
		var avail := peer.get_available_bytes()
		if avail > 0:
			peer.get_partial_data(avail)
		var res: Array = peer.put_partial_data(data)
		if res[0] != OK:
			return false
		var sent: int = res[1]
		if sent > 0:
			bytes_sent += sent
			stalled_since = -1
			data = data.slice(sent) if sent < data.size() else PackedByteArray()
		else:
			var now := Time.get_ticks_msec()
			if stalled_since < 0:
				stalled_since = now
			elif now - stalled_since > STALL_TIMEOUT_MSEC:
				return false
			OS.delay_usec(300)
	return true
