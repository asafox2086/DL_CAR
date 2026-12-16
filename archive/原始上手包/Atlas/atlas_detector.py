#!/usr/bin/env python3
"""Serve the Atlas factory YOLOv5s OM model with Huawei pyACL."""
import argparse
from contextlib import ExitStack
from hmac import compare_digest
from http.server import BaseHTTPRequestHandler, HTTPServer
import json
from pathlib import Path
from statistics import median
import time

import acl
import cv2
import numpy as np


SAMPLE = Path.home() / 'samples/notebooks/01-yolov5'
SIZE = 640
INPUT_DIMS = (1, 3, SIZE, SIZE)
OUTPUT_DIMS = (1, 25200, 85)
MAX_JPEG = 512_000


def checked(result):
    if isinstance(result, tuple):
        value, ret = result
    else:
        value, ret = None, result
    if ret:
        raise RuntimeError(f'AscendCL error {ret}')
    return value


class Detector(ExitStack):
    def load(self, model_path, labels_path):
        self.names = labels_path.read_text().splitlines()
        if len(self.names) != 80:
            raise RuntimeError('Expected all 80 COCO labels')
        checked(acl.init())
        self.callback(acl.finalize)
        checked(acl.rt.set_device(0))
        self.callback(acl.rt.reset_device, 0)
        self.context = checked(acl.rt.create_context(0))
        self.callback(acl.rt.destroy_context, self.context)
        self.model = checked(acl.mdl.load_from_file(str(model_path)))
        self.callback(acl.mdl.unload, self.model)
        self.desc = acl.mdl.create_desc()
        self.callback(acl.mdl.destroy_desc, self.desc)
        checked(acl.mdl.get_desc(self.desc, self.model))
        if acl.mdl.get_num_inputs(self.desc) != 1 or acl.mdl.get_num_outputs(self.desc) != 1:
            raise RuntimeError('Unexpected OM input/output count')
        self.input_set, self.input_ptr, self.input_bytes = self.buffer('input', INPUT_DIMS)
        self.output_set, self.output_ptr, self.output_bytes = self.buffer('output', OUTPUT_DIMS)
        self.host_output = np.empty(OUTPUT_DIMS, dtype=np.float16)
        self.infer(np.zeros(INPUT_DIMS, dtype=np.float16))

    def buffer(self, name, shape):
        size_getter = getattr(acl.mdl, f'get_{name}_size_by_index')
        dims_getter = getattr(acl.mdl, f'get_{name}_dims')
        dtype_getter = getattr(acl.mdl, f'get_{name}_data_type')
        size = size_getter(self.desc, 0)
        if (tuple(checked(dims_getter(self.desc, 0))['dims']) != shape
                or dtype_getter(self.desc, 0) != 1 or size != int(np.prod(shape)) * 2):
            raise RuntimeError(f'Unexpected OM {name} dimensions or data type')
        dataset = acl.mdl.create_dataset()
        self.callback(acl.mdl.destroy_dataset, dataset)
        device = checked(acl.rt.malloc(size, 0))
        self.callback(acl.rt.free, device)
        data = acl.create_data_buffer(device, size)
        self.callback(acl.destroy_data_buffer, data)
        checked(acl.mdl.add_dataset_buffer(dataset, data))
        return dataset, device, size

    def infer(self, tensor):
        checked(acl.rt.memcpy(self.input_ptr, self.input_bytes, tensor.ctypes.data, tensor.nbytes, 1))
        started = time.perf_counter()
        checked(acl.mdl.execute(self.model, self.input_set, self.output_set))
        elapsed = (time.perf_counter() - started) * 1000
        checked(acl.rt.memcpy(self.host_output.ctypes.data, self.host_output.nbytes,
                              self.output_ptr, self.output_bytes, 2))
        return self.host_output, elapsed

    def detect(self, image):
        started = time.perf_counter()
        height, width = image.shape[:2]
        scale = SIZE / max(width, height)
        scaled = cv2.resize(image, (round(width * scale), round(height * scale)))
        x = (SIZE - scaled.shape[1]) // 2
        y = (SIZE - scaled.shape[0]) // 2
        canvas = np.full((SIZE, SIZE, 3), 114, dtype=np.uint8)
        canvas[y:y+scaled.shape[0], x:x+scaled.shape[1]] = scaled[:, :, ::-1]
        tensor = np.ascontiguousarray(canvas.transpose(2, 0, 1)[None], dtype=np.float16)
        tensor *= np.float16(1 / 255)
        raw, latency = self.infer(tensor)
        detections = self.postprocess(raw[0], width, height, scale, x, y)
        return {'backend': 'AscendCL', 'model': 'YOLOv5s-COCO', 'latency_ms': round(latency, 2),
                'server_ms': round((time.perf_counter()-started)*1000, 2), 'detections': detections}

    def postprocess(self, raw, width, height, scale, x, y):
        raw = raw[raw[:, 4] >= .20].astype(np.float32)
        if not len(raw):
            return []
        classes = np.argmax(raw[:, 5:], axis=1)
        scores = raw[:, 4] * raw[np.arange(len(raw)), classes + 5]
        keep = np.isfinite(scores) & np.isfinite(raw[:, :4]).all(axis=1) & (scores >= .25)
        raw, classes, scores = raw[keep], classes[keep], scores[keep]
        boxes = np.column_stack((raw[:, :2] - raw[:, 2:4]/2, raw[:, 2:4]))
        detections = []
        for cls in np.unique(classes):
            indices = np.flatnonzero(classes == cls)
            retained = cv2.dnn.NMSBoxes(boxes[indices].tolist(), scores[indices].tolist(), .24, .45)
            for idx in indices[np.asarray(retained, dtype=np.int32).reshape(-1)]:
                left, top, w, h = boxes[idx]
                pixels = [int(np.clip(round((value-offset)/scale), 0, cap-1))
                          for value, offset, cap in ((left,x,width),(top,y,height),
                                                     (left+w,x,width),(top+h,y,height))]
                if pixels[2] > pixels[0] and pixels[3] > pixels[1]:
                    detections.append({'class_id': int(cls), 'label': self.names[cls],
                                       'confidence': round(float(scores[idx]), 4), 'bbox': pixels})
        return sorted(detections, key=lambda det: -det['confidence'])[:60]


def handler(detector, token):
    class Handler(BaseHTTPRequestHandler):
        timeout = 3

        def reply(self, status, payload):
            body = json.dumps(payload, allow_nan=False).encode()
            self.send_response(status)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == '/health':
                self.reply(200, {'status': 'ready', 'backend': 'AscendCL', 'model': 'YOLOv5s-COCO'})
            else:
                self.reply(404, {'error': 'unknown endpoint'})

        def do_POST(self):
            if self.path != '/detect':
                return self.reply(404, {'error': 'unknown endpoint'})
            if not compare_digest(self.headers.get('Authorization', '').encode(), token):
                return self.reply(401, {'error': 'invalid token'})
            length = self.headers.get('Content-Length', '')
            if not length.isascii() or not length.isdigit() or len(length) > 6 or not 0 < int(length) <= MAX_JPEG:
                return self.reply(413, {'error': 'invalid image size'})
            if self.headers.get_content_type() != 'image/jpeg':
                return self.reply(415, {'error': 'expected image/jpeg'})
            try:
                encoded = np.frombuffer(self.rfile.read(int(length)), dtype=np.uint8)
                image = cv2.imdecode(encoded, cv2.IMREAD_COLOR)
                if image is None or image.shape[0] * image.shape[1] > 2_000_000:
                    return self.reply(400, {'error': 'invalid JPEG'})
                return self.reply(200, detector.detect(image))
            except (cv2.error, RuntimeError, ValueError, OSError) as error:
                print(f'Inference request failed: {error}', flush=True)
                return self.reply(500, {'error': 'inference failed'})

        def log_request(self, code='-', size='-'):
            if str(code) != '200':
                super().log_request(code, size)

    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', type=Path, default=SAMPLE/'yolov5s_bs1.om')
    parser.add_argument('--labels', type=Path, default=SAMPLE/'coco_names.txt')
    parser.add_argument('--image', type=Path, help='Run a local NPU smoke test')
    parser.add_argument('--bind', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8765)
    parser.add_argument('--token-file', type=Path, default=Path.home()/'.config/tb4-atlas/token')
    args = parser.parse_args()
    cv2.setNumThreads(1)
    with Detector() as detector:
        detector.load(args.model, args.labels)
        if args.image:
            image = cv2.imread(str(args.image))
            if image is None:
                raise SystemExit('Cannot read test image')
            runs = [detector.detect(image) for _ in range(5)]
            print(json.dumps({**runs[-1], 'npu_median_ms': median(r['latency_ms'] for r in runs)}))
            return
        token = b'Bearer ' + args.token_file.read_bytes().strip()
        if len(token) < 39:
            raise RuntimeError('Invalid token file')
        with HTTPServer((args.bind, args.port), handler(detector, token)) as server:
            print(f'Atlas YOLOv5s ready on {args.bind}:{args.port}', flush=True)
            server.serve_forever()


if __name__ == '__main__':
    main()
