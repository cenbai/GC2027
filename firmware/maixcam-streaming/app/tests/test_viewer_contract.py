import base64
import json
import pathlib
import shutil
import subprocess
import unittest

from app import params
from app.cam_ws_stream import pack_frame


_NODE_HARNESS = r"""
const fs = require('fs');
const vm = require('vm');
const input = JSON.parse(fs.readFileSync(0, 'utf8'));
const html = fs.readFileSync(input.viewer, 'utf8');
const match = html.match(/<script>([\s\S]*)<\/script>/);
if (!match) throw new Error('viewer script block not found');
const script = match[1];
new Function(script);

const protocolStart = script.indexOf('function unpackMxt1Frame');
const protocolEnd = script.indexOf('function showLatestJpeg');
if (protocolStart < 0 || protocolEnd <= protocolStart) {
  throw new Error('viewer protocol functions not found');
}
const context = {
  ArrayBuffer, DataView, Error, TextDecoder, Uint8Array,
  FRAME_MAGIC: 'MXT1', FRAME_HEADER_BYTES: 8,
  metadataDecoder: new TextDecoder('utf-8', {fatal: true})
};
vm.createContext(context);
vm.runInContext(script.slice(protocolStart, protocolEnd), context);

const packet = Buffer.from(input.packet, 'base64');
const packetBuffer = packet.buffer.slice(packet.byteOffset, packet.byteOffset + packet.byteLength);
const decoded = context.unpackFrame(packetBuffer);

const bare = Buffer.from(input.jpeg, 'base64');
const bareBuffer = bare.buffer.slice(bare.byteOffset, bare.byteOffset + bare.byteLength);
const bareDecoded = context.unpackFrame(bareBuffer);

process.stdout.write(JSON.stringify({
  jpeg: Buffer.from(decoded.jpeg).toString('base64'),
  meta: decoded.meta,
  bareJpeg: Buffer.from(bareDecoded.jpeg).toString('base64'),
  bareMeta: bareDecoded.meta
}));
"""


_RECORDING_NUMBER_HARNESS = r"""
const fs = require('fs');
const vm = require('vm');
const input = JSON.parse(fs.readFileSync(0, 'utf8'));
const html = fs.readFileSync(input.viewer, 'utf8');
const match = html.match(/<script>([\s\S]*)<\/script>/);
if (!match) throw new Error('viewer script block not found');
const script = match[1];
const functionsStart = script.indexOf('function isValidRecordingNumber');
const functionsEnd = script.indexOf('function updateRecordingTime');
if (functionsStart < 0 || functionsEnd <= functionsStart) {
  throw new Error('viewer recording number functions not found');
}
const context = {Number, Set, String};
vm.createContext(context);
vm.runInContext(script.slice(functionsStart, functionsEnd), context);

const cases = [
  [],
  [1, 2, 3, 4, 5, 6],
  [1, 2, 3, 4],
  [1, 2, 4, 5, 6]
].map((numbers) => context.nextRecordingNumber(
  numbers.map((number) => ({number}))));
const migrated = context.migrateRecordingNumbers([
  {id: 'newer', name: 'maixcam_newer.webm', createdAt: 200},
  {id: 'oldest', name: 'maixcam_oldest.webm', createdAt: 100}
]);
const reloaded = context.migrateRecordingNumbers(migrated);

process.stdout.write(JSON.stringify({
  cases,
  formatted: context.formatRecordingName(5),
  migrated: migrated.map(({id, number, name}) => ({id, number, name})),
  reloaded: reloaded.map(({id, number, name}) => ({id, number, name}))
}));
"""


_RECORDING_CADENCE_HARNESS = r"""
const fs = require('fs');
const vm = require('vm');
const input = JSON.parse(fs.readFileSync(0, 'utf8'));
const html = fs.readFileSync(input.viewer, 'utf8');
const match = html.match(/<script>([\s\S]*)<\/script>/);
if (!match) throw new Error('viewer script block not found');
const script = match[1];
const functionStart = script.indexOf('function requestRecordingFrame');
const functionEnd = script.indexOf('function recordingMetadata');
if (functionStart < 0 || functionEnd <= functionStart) {
  throw new Error('viewer recording cadence functions not found');
}
const context = {};
vm.createContext(context);
vm.runInContext(`
  let recordVideoTrack = null;
  let nextRecordFrameAt = 0;
  const RECORD_FRAME_INTERVAL_MS = 1000 / 24;
  ${script.slice(functionStart, functionEnd)}
  let requests = 0;
  recordVideoTrack = {requestFrame() { requests += 1; }};
  requestRecordingFrame(0, true);
  requestRecordingFrame(20);
  requestRecordingFrame(42);
  requestRecordingFrame(80);
  requestRecordingFrame(84);
  globalThis.result = {requests, nextRecordFrameAt};
`, context);
process.stdout.write(JSON.stringify(context.result));
"""


_LATENCY_HARNESS = r"""
const fs = require('fs');
const vm = require('vm');
const input = JSON.parse(fs.readFileSync(0, 'utf8'));
const html = fs.readFileSync(input.viewer, 'utf8');
const match = html.match(/<script>([\s\S]*)<\/script>/);
if (!match) throw new Error('viewer script block not found');
const script = match[1];
const functionStart = script.indexOf('function calculateClockSample');
const functionEnd = script.indexOf('function resetLatencyDisplay');
if (functionStart < 0 || functionEnd <= functionStart) {
  throw new Error('viewer latency functions not found');
}
const context = {};
vm.createContext(context);
vm.runInContext(script.slice(functionStart, functionEnd), context);
const sample = context.calculateClockSample(1000, 5060, 5062, 1122);
process.stdout.write(JSON.stringify({
  sample,
  latency: context.calculateFrameLatency(1300, sample.offsetMs, 5200),
  calibrationOffset: context.calculateCalibrationOffset(185, 150),
  invalidCalibration: context.calculateCalibrationOffset(140, 150),
  invalidSample: context.calculateClockSample(100, 200, 190, 220),
  missingCapture: context.calculateFrameLatency(1300, sample.offsetMs, undefined)
}));
"""


@unittest.skipUnless(shutil.which("node"), "Node.js is not installed")
class ViewerContractTests(unittest.TestCase):
    def test_viewer_decodes_production_mxt1_and_bare_jpeg(self):
        jpeg = b"\xff\xd8viewer-contract\xff\xd9"
        metadata = {
            "version": 1,
            "sequence": 42,
            "width": 640,
            "height": 480,
            "boxes": [{"x": 10, "y": 20, "w": 30, "h": 40,
                       "score": 0.875, "label": "steel-ball"}],
        }
        packet = pack_frame(jpeg, metadata)
        repo_root = pathlib.Path(__file__).resolve().parents[2]
        request = {
            "viewer": str(repo_root / "viewer.html"),
            "packet": base64.b64encode(packet).decode("ascii"),
            "jpeg": base64.b64encode(jpeg).decode("ascii"),
        }

        result = subprocess.run(
            [shutil.which("node"), "-e", _NODE_HARNESS],
            input=json.dumps(request), text=True, capture_output=True,
            timeout=10, check=False)

        self.assertEqual(result.returncode, 0, result.stderr)
        decoded = json.loads(result.stdout)
        self.assertEqual(base64.b64decode(decoded["jpeg"]), jpeg)
        self.assertEqual(decoded["meta"], metadata)
        self.assertEqual(base64.b64decode(decoded["bareJpeg"]), jpeg)
        self.assertIsNone(decoded["bareMeta"])

    def test_viewer_uses_pull_flow_and_avoids_idle_record_canvas_redraws(self):
        repo_root = pathlib.Path(__file__).resolve().parents[2]
        html = (repo_root / "viewer.html").read_text(encoding="utf-8")

        self.assertIn("const FRAME_REQUEST = 'MXT1:NEXT';", html)
        self.assertIn("const CLOCK_PING_PREFIX = 'MXT1:PING:';", html)
        self.assertIn("const CLOCK_PONG_PREFIX = 'MXT1:PONG:';", html)
        self.assertIn("const PULL_SUBPROTOCOL = 'mxt1-pull';", html)
        self.assertIn("const PULL_WINDOW = 2;", html)
        self.assertIn("new WebSocket(url(), PULL_SUBPROTOCOL)", html)
        self.assertIn("socket.protocol === PULL_SUBPROTOCOL", html)
        self.assertIn("socket.send(FRAME_REQUEST);", html)
        self.assertEqual(params.STREAM_FPS, 60)
        self.assertEqual(params.WS_JPEG_QUALITY, 51)
        self.assertFalse(params.WIFI_POWER_SAVE)
        self.assertFalse(params.DEFER_FRAME_PACKING)
        self.assertIn("const RECORD_FPS = 24;", html)
        self.assertIn("recordCanvas.captureStream(0)", html)
        self.assertIn("recordVideoTrack.requestFrame();", html)
        self.assertIn("requestRecordingFrame(performance.now(), true);", html)
        self.assertIn("const RECONNECT_DELAY_MS = 1000;", html)
        self.assertIn("const FRAME_STALE_TIMEOUT_MS = 2500;", html)
        self.assertNotIn("DISPLAY_INTERVAL_MS", html)
        self.assertNotIn("displayTimer", html)
        self.assertIn("displayedFrames++;", html)
        self.assertIn("const displayFps = Math.round(displayedFrames * 1000 / elapsed);", html)
        self.assertIn(
            "const metadataDecoder = new TextDecoder('utf-8', {fatal: true});", html)
        self.assertIn("let pendingPacket = null;", html)
        show_start = html.index("function showLatestJpeg()")
        show_end = html.index("function drawDetectionBoxes", show_start)
        show_code = html[show_start:show_end]
        self.assertNotIn("requestNextFrame(generation);", show_code)
        self.assertIn("const decoder = new Image();", show_code)
        self.assertIn(
            "for (let credit = 0; credit < PULL_WINDOW; credit++)", html)
        connect_start = html.index("function connect()")
        connect_end = html.index("function toggle()", connect_start)
        connect_code = html[connect_start:connect_end]
        self.assertIn("primeFrameWindow(connectionGeneration);", connect_code)
        message_start = connect_code.index("socket.onmessage")
        message_code = connect_code[message_start:]
        self.assertLess(
            message_code.index("typeof e.data === 'string'"),
            message_code.index("requestNextFrame(connectionGeneration);"))
        self.assertLess(
            message_code.index("requestNextFrame(connectionGeneration);"),
            message_code.index("pendingPacket = e.data;"))
        self.assertIn("function scheduleReconnect()", html)
        self.assertIn("function startFrameWatchdog(socket, generation)", html)
        self.assertIn("stopRecording('画面停滞');", html)
        self.assertIn("lastFrameReceivedAt = performance.now();", html)
        self.assertIn("if (autoReconnect && ws === null) connect();", html)
        self.assertIn(
            "const recordingManagerReady = initializeRecordingManager();\n"
            "loadLatencyCalibration();\nrefreshLatencyCalibrationUi();\nconnect();", html)
        self.assertIn(
            "autoReconnect = false;\n    clearReconnectTimer();\n"
            "    clearClockSyncTimer();\n    ws.close();", html)
        self.assertIn("if (recordingActive || needsPriming)", html)
        self.assertNotIn("bytes.slice(FRAME_HEADER_BYTES, jpegEnd)", html)

        manager_start = html.index("async function initializeRecordingManager()")
        manager_end = html.index("async function storeRecording", manager_start)
        manager_code = html[manager_start:manager_end]
        self.assertLess(
            manager_code.index("recordingEntries = migrated.map(recordingMetadata)"),
            manager_code.index("await putDbRecordings(changed);"))
        self.assertIn("catch (error) {\n        migrationError = error;", manager_code)
        self.assertIn('http-equiv="Cache-Control"', html)
        self.assertIn('id="latencyBadge" class="latency-badge"', html)
        self.assertIn('.latency-badge { position:absolute; top:8px; left:8px;', html)
        self.assertIn("updateLatencyDisplay(frame.meta, performance.now());", html)
        self.assertIn('id="latencyCalibrateBtn"', html)
        self.assertIn('id="latencyCalibrateBtn" onclick="openLatencyCalibration()" disabled hidden', html)
        self.assertIn('id="latencyCalibrationDialog"', html)
        self.assertIn("'画面 ≈ ' : '画面 ≥ '", html)
        self.assertIn('LATENCY_CALIBRATION_STORAGE_KEY', html)

    def test_latency_uses_ntp_offset_and_handles_old_frame_metadata(self):
        repo_root = pathlib.Path(__file__).resolve().parents[2]
        request = {"viewer": str(repo_root / "viewer.html")}

        result = subprocess.run(
            [shutil.which("node"), "-e", _LATENCY_HARNESS],
            input=json.dumps(request), text=True, encoding="utf-8", capture_output=True,
            timeout=10, check=False)

        self.assertEqual(result.returncode, 0, result.stderr)
        decoded = json.loads(result.stdout)
        self.assertEqual(decoded["sample"], {"offsetMs": 4000, "roundTripMs": 120})
        self.assertEqual(decoded["latency"], 100)
        self.assertEqual(decoded["calibrationOffset"], 35)
        self.assertIsNone(decoded["invalidCalibration"])
        self.assertIsNone(decoded["invalidSample"])
        self.assertIsNone(decoded["missingCapture"])

    def test_recording_numbers_follow_highest_remaining_recording(self):
        repo_root = pathlib.Path(__file__).resolve().parents[2]
        request = {"viewer": str(repo_root / "viewer.html")}

        result = subprocess.run(
            [shutil.which("node"), "-e", _RECORDING_NUMBER_HARNESS],
            input=json.dumps(request), text=True, encoding="utf-8", capture_output=True,
            timeout=10, check=False)

        self.assertEqual(result.returncode, 0, result.stderr)
        decoded = json.loads(result.stdout)
        self.assertEqual(decoded["cases"], [1, 7, 5, 7])
        self.assertEqual(decoded["formatted"], "视频5.webm")
        self.assertEqual(decoded["migrated"], [
            {"id": "newer", "number": 2, "name": "视频2.webm"},
            {"id": "oldest", "number": 1, "name": "视频1.webm"},
        ])
        self.assertEqual(decoded["reloaded"], decoded["migrated"])

    def test_recording_requests_only_fresh_frames_at_24fps_cadence(self):
        repo_root = pathlib.Path(__file__).resolve().parents[2]
        request = {"viewer": str(repo_root / "viewer.html")}

        result = subprocess.run(
            [shutil.which("node"), "-e", _RECORDING_CADENCE_HARNESS],
            input=json.dumps(request), text=True, encoding="utf-8", capture_output=True,
            timeout=10, check=False)

        self.assertEqual(result.returncode, 0, result.stderr)
        decoded = json.loads(result.stdout)
        self.assertEqual(decoded["requests"], 3)
        self.assertAlmostEqual(decoded["nextRecordFrameAt"], 125.0, places=5)


if __name__ == "__main__":
    unittest.main()
