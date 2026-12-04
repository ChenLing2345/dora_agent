"""Serve an exported ADORA policy on loopback. Install torch, numpy and Pillow here."""
import argparse
import base64
import io
import json
from http.server import BaseHTTPRequestHandler, HTTPServer

import numpy as np
import torch
from PIL import Image


def rgb_tensor(jpeg, device):
    with Image.open(io.BytesIO(base64.b64decode(jpeg, validate=True))) as image:
        pixels = np.array(image.convert('RGB'), copy=True)
    return torch.from_numpy(pixels).permute(2, 0, 1).unsqueeze(0).to(device, torch.float32)/255.


def make_predictor(path, backend, device):
    model = torch.jit.load(path, map_location=device).eval()

    last_operation = None

    @torch.inference_mode()
    def predict(request):
        nonlocal last_operation
        if request['version'] != 1 or request['backend'] != backend:
            raise ValueError('incorrect policy version or backend')
        operation = request['id'].rsplit('/', 1)[0]
        if operation != last_operation and hasattr(model, 'reset'):
            model.reset()
        last_operation = operation
        chest, wrist = [rgb_tensor(request['images'][k], device) for k in ('chest', 'wrist')]
        q = torch.tensor([request['q_rad']], dtype=torch.float32, device=device)
        output = model(chest, wrist, q, request['instruction'])
        result = {'id': request['id'], 'backend': backend}
        if backend == 'wam':
            output, future = output
            if future.ndim != 4 or tuple(future.shape[:2]) != (1, 3) or not torch.isfinite(future).all():
                raise ValueError('expected one finite predicted wrist RGB image')
            pixels = future[0].clamp(0,1).mul(255).byte().permute(1,2,0).cpu().numpy()
            buf = io.BytesIO()
            Image.fromarray(pixels).save(buf, format='JPEG')
            result['next_wrist_jpeg'] = base64.b64encode(buf.getvalue()).decode()
        if output.ndim != 3 or output.shape[0] != 1 or output.shape[2] != 6:
            raise ValueError('expected action chunk [1,H,6]')
        result['actions'] = output[0].cpu().tolist()
        return result

    return predict


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', required=True)
    parser.add_argument('--backend', choices=['vla', 'wam'], required=True)
    parser.add_argument('--device', default='cpu')
    parser.add_argument('--port', type=int, default=8950)
    args = parser.parse_args()
    predict = make_predictor(args.model, args.backend, args.device)

    serve(predict, args.port)


def serve(predict, port):
    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            if self.path != '/infer':
                self.send_error(404)
                return
            try:
                size = int(self.headers.get('Content-Length', 0))
                if not 0 < size < 4_000_000:
                    raise ValueError('invalid request size')
                result = predict(json.loads(self.rfile.read(size)))
                body = json.dumps(result, allow_nan=False).encode()
            except (ValueError, TypeError, KeyError, RuntimeError, OSError) as error:
                self.send_error(422, str(error).splitlines()[0])
                return
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

    with HTTPServer(('127.0.0.1', port), Handler) as server:
        server.serve_forever()


if __name__ == '__main__':
    main()
