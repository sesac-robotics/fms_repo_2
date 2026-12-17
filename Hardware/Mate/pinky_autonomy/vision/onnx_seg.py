#!/usr/bin/env python3
"""
YOLO11-seg ONNX 추론 (PyTorch·ultralytics 없이 onnxruntime + numpy + OpenCV만 사용)
→ 메모리 2GB 로봇(Pinky Pro)에서 돌리기 위한 경량 버전

사용:
    seg = OnnxSeg('best.onnx', conf=0.5, threads=3)
    mask = seg.infer(bgr_image)   # (H, W) uint8 0/1, path 클래스 합집합

YOLO11-seg ONNX 출력 (ultralytics export 기본):
    out0: (1, 4 + nc + 32, N)   박스(cx,cy,w,h) + 클래스 점수 + 마스크 계수 32개
    out1: (1, 32, mh, mw)       프로토타입 마스크 (입력의 1/4 크기)
"""
import time

import cv2
import numpy as np
import onnxruntime as ort


class OnnxSeg:
    def __init__(self, model_path, conf=0.5, threads=3, path_class=0, max_det=10):
        so = ort.SessionOptions()
        so.intra_op_num_threads = threads
        so.inter_op_num_threads = 1
        so.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
        self.sess = ort.InferenceSession(model_path, so, providers=['CPUExecutionProvider'])
        inp = self.sess.get_inputs()[0]
        self.input_name = inp.name
        _, _, self.ih, self.iw = inp.shape  # 고정 크기로 export 해야 함 (예: 320x320)
        if not isinstance(self.ih, int):
            raise ValueError('입력 크기가 고정된 ONNX가 필요합니다 (export 시 dynamic=False)')
        self.conf = conf
        self.path_class = path_class
        self.max_det = max_det
        self.last_ms = 0.0
        # 12-16 (won5 onnx_seg_opencv 에서 가져옴): 기본값이면 예전과 같은 결과
        self.relaxed_conf = None      # conf 넘는 검출이 하나도 없을 때만 대신 쓰는 기준 (None = 끔)
        self.ignore_top = 0.0         # 화면 위쪽 이 비율에 중심이 있는 검출은 버림 (floor_view 가린 부분)
        self.best_score = 0.0         # 마지막 프레임의 path 최고 점수 (상태 표시용)

    # ---------- 전처리: letterbox (ultralytics와 동일하게 비율 유지 + 114 회색 패딩) ----------
    def _letterbox(self, img):
        h, w = img.shape[:2]
        r = min(self.ih / h, self.iw / w)
        nh, nw = int(round(h * r)), int(round(w * r))
        top = (self.ih - nh) // 2
        left = (self.iw - nw) // 2
        canvas = np.full((self.ih, self.iw, 3), 114, np.uint8)
        canvas[top:top + nh, left:left + nw] = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
        return canvas, r, top, left, nh, nw

    def infer(self, bgr):
        t0 = time.perf_counter()
        if bgr.ndim == 2:
            bgr = cv2.cvtColor(bgr, cv2.COLOR_GRAY2BGR)
        H, W = bgr.shape[:2]
        lb, r, top, left, nh, nw = self._letterbox(bgr)
        x = cv2.cvtColor(lb, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
        x = np.ascontiguousarray(x.transpose(2, 0, 1)[None])

        outs = self.sess.run(None, {self.input_name: x})
        det = next(o for o in outs if o.ndim == 3)[0]      # (4+nc+32, N)
        proto = next(o for o in outs if o.ndim == 4)[0]    # (32, mh, mw)
        nm = proto.shape[0]
        nc = det.shape[0] - 4 - nm

        scores_all = det[4:4 + nc]                          # (nc, N)
        cls = scores_all.argmax(0)
        scores = scores_all.max(0)
        # 회색 여백이나 가린 윗부분을 바닥으로 본 검출이 진짜 바닥보다 점수가 높을 때가 있음 (won5 12-13)
        in_view = (det[1] > top + nh * self.ignore_top) & (det[1] < top + nh)
        path_scores = np.where((cls == self.path_class) & in_view, scores, 0.0)
        self.best_score = float(path_scores.max())
        keep = path_scores >= self.conf
        if not keep.any() and self.relaxed_conf is not None and self.best_score >= self.relaxed_conf:
            keep = path_scores >= self.relaxed_conf
        out = np.zeros((H, W), np.uint8)
        if not keep.any():
            self.last_ms = (time.perf_counter() - t0) * 1000
            return out

        idx = np.flatnonzero(keep)
        idx = idx[np.argsort(-scores[idx])][:self.max_det]   # 상위 몇 개만 (합집합이라 NMS 불필요)
        boxes = det[:4, idx].T                               # (k, 4) cx,cy,w,h (입력 픽셀)
        coefs = det[4 + nc:, idx].T                          # (k, 32)

        mh, mw = proto.shape[1:]
        m = 1.0 / (1.0 + np.exp(-(coefs @ proto.reshape(nm, -1))))   # (k, mh*mw)
        m = m.reshape(-1, mh, mw)

        # 박스 밖은 0 (ultralytics crop_mask와 동일)
        sx, sy = mw / self.iw, mh / self.ih
        xs = np.arange(mw)[None, None, :]
        ys = np.arange(mh)[None, :, None]
        x1 = ((boxes[:, 0] - boxes[:, 2] / 2) * sx)[:, None, None]
        x2 = ((boxes[:, 0] + boxes[:, 2] / 2) * sx)[:, None, None]
        y1 = ((boxes[:, 1] - boxes[:, 3] / 2) * sy)[:, None, None]
        y2 = ((boxes[:, 1] + boxes[:, 3] / 2) * sy)[:, None, None]
        m = m * ((xs >= x1) & (xs < x2) & (ys >= y1) & (ys < y2))

        union = m.max(0)                                     # (mh, mw) 확률
        union = cv2.resize(union, (self.iw, self.ih), interpolation=cv2.INTER_LINEAR)
        union = union[top:top + nh, left:left + nw]          # 패딩 제거
        union = cv2.resize(union, (W, H), interpolation=cv2.INTER_LINEAR)
        out = (union > 0.5).astype(np.uint8)
        self.last_ms = (time.perf_counter() - t0) * 1000
        return out
