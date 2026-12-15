"""딸기 병해 및 숙성도 판정 파이프라인 — AI 서버(FastAPI) 추론 모듈.

사용 예:
    from app.strawberry.strawberry_pipeline import StrawberryPipeline
    pipe = StrawberryPipeline.load('/path/to/weights', 'config_current.json')
    res = pipe.inspect(frame_bgr, robot_id=2, task_id=1031, camera='side')
    pipe.close()
"""
import base64, collections, copy, datetime, json, os, sys, threading, time
from types import SimpleNamespace

import cv2
import numpy as np

DISEASES = ('잿빛곰팡이병', '흰가루병', '병해')  # 병해 = 종류 미확정
YOLO2CLS = {0: '잿빛곰팡이병', 1: '흰가루병'}
MEAN = np.array([0.485, 0.456, 0.406], np.float32)
STD = np.array([0.229, 0.224, 0.225], np.float32)
HERE = os.path.dirname(os.path.abspath(__file__))

DEFAULT_JUDGE = dict(conf=0.25, imgsz=[1280, 640], small_conf=0.5, small_nmax=0.9, suspect_conf=0.4, suspect_nmax=0.9,
                     suspect_thr=0.4, type_min_px=100, type_conf=0.8)
DEFAULT_CAMERA = dict(classifier2='', min_px=150, thr=0.5, defer_small=True, track_window=10, track_confirm=3, track_promote=7,
                      track_min_frames=3, vel_hold_max=10, vel_decay=1.0)


# ---------------------------------------------------------------- 공통 도구 (서버와 같은 식)
def to_tensor(bgr):
    """가운데 정사각형 → 512 → 정규화 (finetune/fit_ood.to_tensor 와 같음)"""
    h, w = bgr.shape[:2]; s = min(h, w)
    bgr = bgr[(h - s) // 2:(h - s) // 2 + s, (w - s) // 2:(w - s) // 2 + s]
    rgb = cv2.resize(bgr, (512, 512), interpolation=cv2.INTER_AREA)[:, :, ::-1]
    return ((rgb.astype(np.float32) / 255.0 - MEAN) / STD).transpose(2, 0, 1)


def crop_box(img, b, margin=0.15):
    H, W = img.shape[:2]
    x0, y0, x1, y1 = b
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    s = max(1, int(min(max(x1 - x0, y1 - y0) * (1 + 2 * margin), W, H)))
    xa = int(np.clip(cx - s / 2, 0, max(0, W - s)))
    ya = int(np.clip(cy - s / 2, 0, max(0, H - s)))
    return img[ya:ya + s, xa:xa + s]


def _inside(c, b, pad=0.1):
    w, h = b[2] - b[0], b[3] - b[1]
    return b[0] - w * pad <= c[0] <= b[2] + w * pad and b[1] - h * pad <= c[1] <= b[3] + h * pad


def _iou(a, b):
    ix = max(0, min(a[2], b[2]) - max(a[0], b[0])); iy = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    return inter / ((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter + 1e-9)


# ---------------------------------------------------------------- [12-09] 숙성도 분류기 (딸기 박스 크롭 → 미숙/반숙/완숙)
_RIPE_KEY = {'미숙': 'unripe', '반숙': 'half', '완숙': 'ripe', '비완숙': 'unripe'}


class _Ripeness:
    """딸기 박스 둘레 10% 여유 크롭 → RGB → size×size → ImageNet 정규화 후 3단계 숙성도(미숙/반숙/완숙) 분류"""

    def __init__(self, path, dev, min_px=24, min_conf=0.5):
        import torch, torchvision
        self.torch, self.dev = torch, dev
        # [12-09] 미정 기준: 박스 짧은 변 < min_px 또는 최고 확률 < min_conf 이면 분류 안 함(None).
        self.min_px, self.min_conf = float(min_px), float(min_conf)
        self.last_why = []
        ck = torch.load(path, map_location='cpu', weights_only=False)
        self.classes, self.size = list(ck['classes']), int(ck.get('size', 224))
        if ck['arch'] == 'effv2s':
            m = torchvision.models.efficientnet_v2_s(weights=None)
            m.classifier[1] = torch.nn.Linear(m.classifier[1].in_features, len(self.classes))
        else:
            m = torchvision.models.resnet50(weights=None)
            m.fc = torch.nn.Linear(m.fc.in_features, len(self.classes))
        m.load_state_dict(ck['state_dict'])
        self.net = m.to(dev).eval()
        self.name = os.path.basename(os.path.dirname(path))
        self.mean = np.array([0.485, 0.456, 0.406], np.float32); self.std = np.array([0.229, 0.224, 0.225], np.float32)

    def __call__(self, frame, boxes):
        """boxes: [[x0,y0,x1,y1], ...] → ['ripe'|'half'|'unripe'|None, ...]  (None = 미정)"""
        self.last_why = [None] * len(boxes)
        if not boxes:
            return []
        H, W = frame.shape[:2]; X = []; idx = []
        for j, (x0, y0, x1, y1) in enumerate(boxes):
            if min(x1 - x0, y1 - y0) < self.min_px:
                self.last_why[j] = 'small'; continue
            px, py = (x1 - x0) * 0.1, (y1 - y0) * 0.1
            c = frame[int(max(0, y0 - py)):int(min(H, y1 + py)), int(max(0, x0 - px)):int(min(W, x1 + px))]
            if c.size == 0:
                self.last_why[j] = 'empty_crop'; continue
            c = cv2.resize(cv2.cvtColor(c, cv2.COLOR_BGR2RGB), (self.size, self.size)).astype(np.float32) / 255
            X.append(((c - self.mean) / self.std).transpose(2, 0, 1)); idx.append(j)
        out = [None] * len(boxes)
        if not X:
            return out
        torch = self.torch
        with torch.no_grad():
            pr = torch.softmax(self.net(torch.from_numpy(np.stack(X)).to(self.dev)), 1).cpu().numpy()
        for j, row in zip(idx, pr):
            if float(row.max()) < self.min_conf:
                self.last_why[j] = 'low_conf'
            else:
                out[j] = _RIPE_KEY[self.classes[int(row.argmax())]]
        return out


# ---------------------------------------------------------------- 분류기
class _Classifier:
    """ResNet50(서버 v5) 은 서버와 같은 features() 경로, 다른 구조(EfficientNetV2-S 등)는 forward. 둘 다 fp16 autocast"""

    def __init__(self, path, dev, root=None):
        import torch, torchvision
        self.torch, self.dev = torch, dev
        ck = torch.load(path, map_location='cpu', weights_only=False)
        self.arch = ck.get('arch', 'resnet50')
        n_cls = len(ck['classes'])
        if self.arch == 'resnet50':
            m = torchvision.models.resnet50(weights=None)
            m.fc = torch.nn.Linear(m.fc.in_features, n_cls)
        elif self.arch == 'effv2s':
            m = torchvision.models.efficientnet_v2_s(weights=None)
            m.classifier[1] = torch.nn.Linear(m.classifier[1].in_features, n_cls)
        elif self.arch == 'mbv3s':
            m = torchvision.models.mobilenet_v3_small(weights=None)
            m.classifier[3] = torch.nn.Linear(m.classifier[3].in_features, n_cls)
        else:
            raise ValueError(f'지원하지 않는 분류기 구조: {self.arch}')
        sd = ck.get('model_state_dict', ck.get('state_dict', ck))
        m.load_state_dict(sd)
        self.net = m.to(dev).eval()
        self.classes = list(ck['classes'])
        self.name = os.path.basename(os.path.dirname(path)) if os.path.basename(path) == 'best.pt' else os.path.basename(path)

    def logits(self, batch):
        torch = self.torch
        x = torch.from_numpy(np.ascontiguousarray(batch)).to(self.dev)
        with torch.no_grad(), torch.autocast('cuda', dtype=torch.float16, enabled=self.dev == 'cuda'):
            if self.arch == 'resnet50':
                m = self.net
                x = m.maxpool(m.relu(m.bn1(m.conv1(x))))
                x = m.layer4(m.layer3(m.layer2(m.layer1(x))))
                out = m.fc(torch.flatten(m.avgpool(x), 1))
            else:
                out = self.net(x)
        return out.float().cpu().numpy()


# ---------------------------------------------------------------- 세션 (추적·경보 상태). fruits 플러그인 process() 를 옮김
class _Session:
    def __init__(self, task_id, p, fruit_conf):
        self.task, self.p, self.conf = task_id, p, fruit_conf
        self.t, self.frames, self.seq = time.time(), 0, 0
        self.trackers = []  # ultralytics BoT-SORT 추적기 (세션마다 따로)
        self.tracks, self.ltracks, self.lnext = {}, {}, 1
        self.prev_g, self.vel, self.vel_hold = None, (0.0, 0.0), 0
        self.alarms = collections.deque(maxlen=30); self.alarm_seq = 0
        self.merges = []  # [12-08] 이어 받기 기록 (시험·확인용)
        # [12-09] 같은 사진에 흩어진 같은 병 반점(딸기 밖 L 추적)은 1건: 지금(또는 직전) 사진에 보이는 같은 병 경보 L 과
        # 가까우면(박스 빈틈 ≤ 큰 박스 긴 변 × CLUSTER_GAP) 묶음. 시간·구역으로는 묶지 않음. 딸기 추적 경보는 건드리지 않음
        self.cluster_group = True
        self.cluster_merged = []  # 묶여서 경보를 안 낸 기록 (시험·확인용)

    # ------------------------------------------------ [12-08] 병반 추적(L) ↔ 딸기 추적 이어 받기
    # 딸기 YOLO 가 병든 딸기를 깜빡 잡았다 놓치면 같은 병반의 판정 기록이 L 과 딸기 추적으로 갈라져 경보 장 수를 못 채움.
    # 같은 대상일 때만 기록(hist)·경보 상태를 넘김: 직전 HANDOVER_GAP 장 안에 보였고, 자리가 겹치고(중심 안 또는 IoU>0.3),
    # 후보가 딱 하나일 때. 병 종류는 따지지 않음 (초기 병반은 종류가 바뀔 수 있음, 종류는 _confirm 다수결).
    HANDOVER_GAP = 2

    @staticmethod
    def _same_place(a, b):
        ca = ((a[0] + a[2]) / 2, (a[1] + a[3]) / 2)
        return _inside(ca, b) or _iou(a, b) > 0.3

    def _take_from_lesion(self, ft, fid, fb, all_fruit_boxes):
        """딸기 추적 ft(fid, 지금 박스 fb)가 병반을 처음 품을 때, 같은 자리의 최근 L 추적 기록을 이어 받음"""
        cands = [(lid, lt) for lid, lt in self.ltracks.items()
                 if lt.get('box') is not None and self.frames - lt.get('last', -99) <= self.HANDOVER_GAP and self._same_place(lt['box'], fb)]
        if len(cands) != 1:
            return
        lid, lt = cands[0]
        if sum(self._same_place(lt['box'], ob) for ob in all_fruit_boxes) != 1:  # 그 병반 자리에 딸기가 둘 이상이면 애매 → 안 이음
            return
        add = list(lt['own']) if lt.get('origin') == fid else list(lt['hist'])
        ft['hist'] = collections.deque(list(ft['hist']) + add, maxlen=self.p.track_window)
        if lt.get('alarm') and not ft.get('alarm') and 'cluster' not in lt['alarm']:  # 반점 묶음은 딸기 밖 기준 → 딸기는 따로 경보
            ft['alarm'] = lt['alarm']
        self.merges.append({'frame': self.frames, 'kind': 'L→딸기', 'src': lid, 'dst': fid, 'added': add,
                            'src_box': [round(v) for v in lt['box']], 'dst_box': [round(v) for v in fb]})
        del self.ltracks[lid]

    def _give_to_lesion(self, lt, lid, db, taken):
        """새 L 추적이 생길 때, 같은 자리에 직전까지 있던 딸기 추적 기록을 이어 받음 (딸기를 놓친 경우)"""
        cands = [(fid, ft) for fid, ft in self.tracks.items()
                 if fid not in taken and ft.get('box') is not None and 0 < self.frames - ft.get('last', -99) <= self.HANDOVER_GAP
                 and self._same_place(db, ft['box'])]
        if len(cands) != 1:
            return
        fid, ft = cands[0]
        if not any(s != '정상' for s in ft['hist']):  # 병반 기록이 없는 딸기는 넘길 것이 없음
            return
        taken.add(fid)
        lt['hist'].extend(ft['hist']); lt['origin'] = fid
        if ft.get('alarm'):
            lt['alarm'] = ft['alarm']
        self.merges.append({'frame': self.frames, 'kind': '딸기→L', 'src': fid, 'dst': lid, 'added': list(ft['hist']),
                            'src_box': [round(v) for v in ft['box']], 'dst_box': [round(v) for v in db]})

    @staticmethod
    def _status(b, dets):
        st = '정상'
        for d in dets:
            if d['cls'] != '정상':
                lab = d['cls']
            elif d.get('suspect'):
                lab = '의심:' + d['suspect']
            else:
                continue
            if st != '정상' and lab.startswith('의심'):
                continue
            db = d['box']; ctr = ((db[0] + db[2]) / 2, (db[1] + db[3]) / 2)
            if _inside(ctr, b) or _iou(db, b) > 0.3:
                st = lab
                if not lab.startswith('의심'):
                    break
        return st

    def _confirm(self, t):
        h = list(t['hist'])
        dz = collections.Counter(s for s in h if s in DISEASES)
        sus = collections.Counter(s.split(':')[1] for s in h if s.startswith('의심:'))

        def kind(c):
            c = collections.Counter({k: v for k, v in c.items() if k != '병해'})
            return c.most_common(1)[0][0] if c else '병해'
        n = sum(dz.values())
        if n >= self.p.track_confirm:
            return kind(dz), f'병해 {n}/{len(h)}프레임'
        if n + sum(sus.values()) >= self.p.track_promote:
            return kind(dz + sus), f'의심 반복 승격 ({sum(dz.values())}병해+{sum(sus.values())}의심)/{len(h)}프레임'
        return None, None

    def _alarm(self, t, tid, k, why, frame, b):
        H, W = frame.shape[:2]
        x0, y0, x1, y1 = map(int, b)
        cx0, cy0 = max(0, min(W, x0)), max(0, min(H, y0))
        cx1, cy1 = max(0, min(W, x1)), max(0, min(H, y1))
        th = cv2.resize(frame[cy0:cy1, cx0:cx1], (72, 72)) if cx1 > cx0 and cy1 > cy0 else None
        self.alarm_seq += 1
        t['alarm'] = {'seq': self.alarm_seq, 'box': [x0, y0, x1, y1], 'id': tid, 'cls': k, 'why': why,
                      'time': datetime.datetime.now().strftime('%H:%M:%S'),
                      'thumb': ('data:image/jpeg;base64,' + base64.b64encode(cv2.imencode('.jpg', th)[1]).decode()) if th is not None else None}
        self.alarms.appendleft(t['alarm'])

    def _global_shift(self, frame):
        H, W = frame.shape[:2]; w = 320
        g = cv2.cvtColor(cv2.resize(frame, (w, max(1, int(w * H / W)))), cv2.COLOR_BGR2GRAY).astype(np.float32)
        prev, self.prev_g = self.prev_g, g
        if prev is None or prev.shape != g.shape:
            return 0.0, 0.0
        (dx, dy), resp = cv2.phaseCorrelate(prev, g, cv2.createHanningWindow(g.shape[::-1], cv2.CV_32F))
        if resp >= 0.2:
            self.vel, self.vel_hold = (dx * W / w, dy * H / g.shape[0]), 0
            return self.vel
        self.vel_hold += 1  # 무늬 없는 구간: 직전 이동량 이어 쓰기 (vel_hold_max 장까지, 장마다 vel_decay 배)
        if self.vel_hold > self.p.vel_hold_max:
            return (0.0, 0.0)
        f = self.p.vel_decay ** self.vel_hold
        return (self.vel[0] * f, self.vel[1] * f)

    def _shift_all(self, dx, dy):
        if not (dx or dy):
            return
        for t in list(self.ltracks.values()) + list(self.tracks.values()):
            if t.get('box') is not None:
                b = t['box']; t['box'] = [b[0] + dx, b[1] + dy, b[2] + dx, b[3] + dy]

    def _dup_of(self, b, me):
        ctr = ((b[0] + b[2]) / 2, (b[1] + b[3]) / 2)
        for tid, t in list(self.ltracks.items()) + list(self.tracks.items()):
            a = t.get('alarm')
            if tid == me or not a or a.get('dup_of') is not None or t.get('box') is None:
                continue
            ob = t['box']
            if _iou(b, ob) > 0.2 or _inside(ctr, ob, pad=0.3) or _inside(((ob[0] + ob[2]) / 2, (ob[1] + ob[3]) / 2), b, pad=0.3):
                return tid
        return None

    def _fire(self, t, tid, k, why, frame, b):
        d = self._dup_of(b, tid)
        if d is not None:
            t['alarm'] = {'dup_of': d, 'cls': k}
            return
        if str(tid).startswith('L') and self.cluster_group:
            c = self._cluster_of(b, tid, k)
            if c is not None:
                t['alarm'] = {'dup_of': c, 'cls': k, 'cluster': True}
                self.cluster_merged.append({'frame': self.frames, 'track': tid, 'cls': k, 'first': c, 'box': [round(v) for v in b]})
                return
        self._alarm(t, tid, k, why, frame, b)

    CLUSTER_GAP, CLUSTER_RECENT = 0.25, 1  # 0.5 는 A 카드 시뮬에서 붙은 다른 카드(A01 잎↔A02 열매)를 묶음, 0~0.25 는 13/15·중복 0 (12-09)

    def _cluster_of(self, b, me, k):
        """지금(직전 CLUSTER_RECENT 장 포함) 보이는 같은 병 경보 L 추적 중 b 와 가까운 것 → 그 경보의 원래 번호"""
        for lid, lt in self.ltracks.items():
            a = lt.get('alarm')
            if lid == me or not a or a.get('cls') != k or lt.get('box') is None or self.frames - lt.get('last', -99) > self.CLUSTER_RECENT:
                continue
            ob = lt['box']
            gx = max(0.0, max(b[0], ob[0]) - min(b[2], ob[2])); gy = max(0.0, max(b[1], ob[1]) - min(b[3], ob[3]))
            size = max(b[2] - b[0], b[3] - b[1], ob[2] - ob[0], ob[3] - ob[1])
            if (gx * gx + gy * gy) ** 0.5 <= self.CLUSTER_GAP * size:
                return a.get('dup_of', lid)
        return None

    def _track_lesions(self, frame, dets, fruit_boxes):
        cur = []
        for d in dets:
            lab = d['cls'] if d['cls'] != '정상' else ('의심:' + d['suspect'] if d.get('suspect') else None)
            if lab is None:
                continue
            db = d['box']; ctr = ((db[0] + db[2]) / 2, (db[1] + db[3]) / 2)
            if any(_inside(ctr, fb) or _iou(db, fb) > 0.3 for fb in fruit_boxes):
                continue
            cur.append((db, lab))
        used, out, taken = set(), [], set()
        for db, lab in cur:
            best, bs = None, 0.0
            for lid, t in self.ltracks.items():
                if lid in used:
                    continue
                tb = t['box']; sz = max(tb[2] - tb[0], tb[3] - tb[1], 1)
                dist = ((db[0] + db[2] - tb[0] - tb[2]) ** 2 + (db[1] + db[3] - tb[1] - tb[3]) ** 2) ** 0.5 / 2
                score = max(_iou(db, tb), 1 - dist / (0.6 * sz))
                if score > max(bs, 0.2):
                    best, bs = lid, score
            if best is None:
                best = f'L{self.lnext}'; self.lnext += 1
                self.ltracks[best] = {'hist': collections.deque(maxlen=self.p.track_window), 'frames': 0, 'alarm': None, 'own': []}
                self._give_to_lesion(self.ltracks[best], best, db, taken)  # [12-08] 딸기를 놓친 경우 이어 받기
            t = self.ltracks[best]; used.add(best)
            t['box'] = db; t['miss'] = 0; t['frames'] += 1; t['hist'].append(lab); t['last'] = self.frames
            t.setdefault('own', []).append(lab)
            k, why = self._confirm(t)
            if k and not t['alarm']:
                self._fire(t, best, k, why, frame, db)
            out.append({'id': best, 'box': db, 'confirmed': k})
        for lid in list(self.ltracks):
            if lid not in used:
                self.ltracks[lid]['miss'] = self.ltracks[lid].get('miss', 0) + 1
                t = self.ltracks[lid]; b = t['box']; H, W = frame.shape[:2]
                gone = b[2] < 0 or b[0] > W or b[3] < 0 or b[1] > H
                if t['alarm'] and self.vel_hold == 0 and abs(self.vel[0]) < 3 and abs(self.vel[1]) < 3:
                    t['miss'] -= 1
                if gone or t['miss'] > self.p.track_window * 2:
                    del self.ltracks[lid]
        return out

    def process(self, frame, dets, r, ripeness=None):
        """r: 이 세션 추적기로 돌린 딸기 YOLO 결과. ripeness: 숙성도 분류기(있으면 YOLO 의 ripe/unripe 대신 씀, [12-09])"""
        ids = r.boxes.id.int().tolist() if r.boxes.id is not None else [None] * len(r.boxes)
        xyxy = r.boxes.xyxy.tolist()
        yk = [('ripe' if int(k) == 0 else 'unripe') for k in r.boxes.cls.tolist()]
        if ripeness is None:
            rk = yk
        else:
            try:
                rk = list(ripeness(frame, xyxy))
            except Exception:  # 분류기 오류여도 판정은 계속, 그 딸기들은 미정
                rk = [None] * len(xyxy)
        boxes = [(b, c, k, i) for b, c, k, i in zip(xyxy, r.boxes.conf.tolist(), rk, ids)]
        fruits = []
        all_boxes = [b for b, _, _, _ in boxes]
        for j, (b, c, ripe, tid) in enumerate(boxes):
            st = self._status(b, dets)
            f = {'box': b, 'conf': round(c, 2), 'status': st, 'ripe': ripe, 'id': tid, 'confirmed': None}
            if tid is not None:
                t = self.tracks.setdefault(tid, {'frames': 0, 'hist': collections.deque(maxlen=self.p.track_window),
                                                 'ripe': collections.Counter(), 'yripe': collections.Counter(),
                                                 'alarm': None, 'maxc': 0.0})
                shown = max(t['maxc'], c) >= self.conf and not (t['frames'] + 1 < self.p.track_min_frames and c < self.conf)
                if st != '정상' and shown:  # [12-08] 병반을 품은(화면에 나오는) 딸기: 같은 자리 최근 L 추적 기록 이어 받기
                    self._take_from_lesion(t, tid, b, all_boxes)
                t['maxc'] = max(t['maxc'], c); t['frames'] += 1; t['hist'].append(st); t['box'] = b
                if ripe is not None:
                    t['ripe'][ripe] += 1
                t['yripe'][yk[j]] += 1  # [12-09] 딸기 YOLO 익음/미숙 칸도 따로 셈
                t['last'] = self.frames
                k, why = self._confirm(t)
                f['confirmed'] = k
                if k and not t['alarm'] and t['maxc'] >= self.conf:
                    self._fire(t, tid, k, why, frame, b)
                if t['maxc'] < self.conf or (t['frames'] < self.p.track_min_frames and c < self.conf):
                    continue
            elif c < self.conf:
                continue
            fruits.append(f)
        lesions = self._track_lesions(frame, dets, [f['box'] for f in fruits])
        return fruits, lesions


def _ripeness_counts(seen, has_clf):
    """[12-09] 딸기 추적별 다수결로 숙성도 개수.
    - 분류기(3단계): ripe·half_ripe·unripe, 한 번도 분류 못 한 딸기 = undetermined(미정)
    - 딸기 YOLO(2칸): yolo_ripe·yolo_unripe (항상 셈)
    - 합 확인: fruits = yolo_ripe + yolo_unripe = ripe + half_ripe + unripe + undetermined"""
    maj = [t['ripe'].most_common(1)[0][0] if t['ripe'] else None for t in seen]
    ymaj = [t['yripe'].most_common(1)[0][0] if t.get('yripe') else None for t in seen]
    return {'fruits': len(seen), 'ripe': maj.count('ripe'), 'unripe': maj.count('unripe'),
            'half_ripe': maj.count('half') if has_clf else None,
            'undetermined': maj.count(None) if has_clf else None,
            'yolo_ripe': ymaj.count('ripe'), 'yolo_unripe': ymaj.count('unripe')}


# ---------------------------------------------------------------- 파이프라인
class StrawberryPipeline:
    @classmethod
    def load(cls, weights_dir, config):
        """weights_dir: 설정 속 상대 경로의 기준 폴더. config: dict 또는 JSON 파일 경로"""
        if isinstance(config, str):
            with open(config, encoding='utf-8') as f:
                config = json.load(f)
        return cls(weights_dir, copy.deepcopy(config))

    def __init__(self, weights_dir, cfg):
        import torch
        from ultralytics import YOLO
        self.torch = torch
        self.root = weights_dir
        self.dev = 'cuda' if torch.cuda.is_available() else 'cpu'
        P = lambda p: p if (not p or os.path.isabs(p)) else os.path.join(weights_dir, p)  # noqa: E731
        self.judge = SimpleNamespace(**{**DEFAULT_JUDGE, **cfg.get('judge', {})})
        self.ttl = float(cfg.get('session_ttl_sec', 120))
        self.cluster_group = bool(cfg.get('cluster_group_off_fruit', True))
        rp = cfg.get('ripeness_classifier')  # [12-09] 숙성도 분류기 (없으면 딸기 YOLO 의 ripe/unripe, half_ripe=None)
        self.ripeness = (_Ripeness(P(rp), self.dev, min_px=cfg.get('ripeness_min_px', 24), min_conf=cfg.get('ripeness_min_conf', 0.5))
                         if rp else None)
        self.fruit_conf = float(cfg.get('fruit_conf', 0.4)); self.fruit_imgsz = int(cfg.get('fruit_imgsz', 640))
        self.tracker_yaml = P(cfg.get('tracker', os.path.join(HERE, 'botsort_gmc.yaml')))
        self.fruit = YOLO(P(cfg['fruit_model'])); self.fruit_name = os.path.basename(os.path.dirname(os.path.dirname(P(cfg['fruit_model']))))
        self.lock = threading.Lock()
        cache = {}

        def get(kind, path):
            if (kind, path) not in cache:
                cache[(kind, path)] = YOLO(path) if kind == 'yolo' else _Classifier(path, self.dev, weights_dir)
            return cache[(kind, path)]
        self.cams = {}
        enabled = cfg.get('enabled_cameras') or list(cfg['cameras'])
        for cam in enabled:
            c = {**DEFAULT_CAMERA, **cfg['cameras'][cam]}
            clf = get('clf', P(c['classifier'])); clf2 = get('clf', P(c['classifier2'])) if c['classifier2'] else None
            assert clf.classes == ['정상', '잿빛곰팡이병', '흰가루병'], clf.classes
            ly = P(c['lesion_yolo'])
            self.cams[cam] = SimpleNamespace(**c, ym=get('yolo', ly), clf=clf, clf2=clf2,
                                             name=f"{os.path.basename(os.path.dirname(os.path.dirname(ly)))} + {clf.name}" + (f' + {clf2.name}' if clf2 else ''))
        self.sessions = {}
        self.config = cfg

    def describe(self):
        """설정 요약 (health 확인용)"""
        keys = ('min_px', 'thr', 'defer_small', 'track_window', 'track_confirm', 'track_promote', 'track_min_frames', 'vel_hold_max', 'vel_decay')
        return {'device': self.dev, 'fruit_model': self.fruit_name, 'ripeness_model': self.ripeness.name if self.ripeness else None,
                'judge': vars(self.judge),
                'cameras': {k: {'pipeline': c.name, **{x: getattr(c, x) for x in keys}} for k, c in self.cams.items()},
                'sessions': [{'robot_id': k[0], 'camera': k[1], 'task_id': s.task, 'frames': s.frames, 'idle_sec': round(time.time() - s.t, 1)}
                             for k, s in self.sessions.items()]}

    # ---- 병반 판정 (서버 _judge, defer_small 경로)
    def _judge(self, frame, c):
        torch, J = self.torch, self.judge
        import torchvision
        dev = 0 if self.dev == 'cuda' else 'cpu'
        rs = [c.ym.predict(frame, conf=J.conf, imgsz=sz, verbose=False, device=dev)[0] for sz in J.imgsz if sz]
        B = [b for r in rs for b in r.boxes]
        if len(rs) > 1 and B:
            keep = torchvision.ops.nms(torch.cat([b.xyxy for b in B]).float().cpu(), torch.cat([b.conf for b in B]).float().cpu(), 0.5).tolist()
            B = [B[i] for i in keep]
        dets = [{'box': [float(v) for v in b.xyxy[0].tolist()], 'yolo_cls': YOLO2CLS[int(b.cls)], 'yolo_conf': float(b.conf)} for b in B]
        if not dets:
            return dets
        CL = c.clf.classes
        batch = np.stack([to_tensor(crop_box(frame, d['box'])) for d in dets])
        probs = torch.softmax(torch.as_tensor(c.clf.logits(batch)).float(), 1).numpy()
        if c.clf2 is not None:
            probs = (probs + torch.softmax(torch.as_tensor(c.clf2.logits(batch)).float(), 1).numpy()) / 2
        gi, pi = CL.index('잿빛곰팡이병'), CL.index('흰가루병')
        tp = probs[:, [gi, pi]] / np.maximum(probs[:, [gi, pi]].sum(1, keepdims=True), 1e-6)
        for d, p, t in zip(dets, probs, tp):
            k = int(p.argmax())
            d['probs'] = {cl: round(float(x), 3) for cl, x in zip(CL, p)}
            x0, y0, x1, y1 = d['box']
            d['v2_used'] = max(x1 - x0, y1 - y0) >= c.min_px
            if d['v2_used']:
                d['p'] = float(p[k])
                d['cls'] = CL[k] if CL[k] != '정상' and p[k] >= c.thr else '정상'
            elif c.defer_small:  # 작은(먼) 박스: 판정 보류. 관제에 안 올림 (12-06 사용자 결정)
                d['p'] = d['yolo_conf']; d['cls'] = '정상'; d['defer'] = d['yolo_conf'] >= J.small_conf
                d['suspect'] = None; d['type_p'] = {}
                continue
            else:
                d['p'] = d['yolo_conf']
                ok = d['yolo_conf'] >= J.small_conf and p[CL.index('정상')] < J.small_nmax
                d['cls'] = d['yolo_cls'] if ok else '정상'
            d['suspect'] = None
            if d['cls'] == '정상':
                if d['v2_used']:
                    j = 1 + int(np.argmax([p[CL.index(x)] for x in ('잿빛곰팡이병', '흰가루병')]))
                    q = float(p[CL.index(('잿빛곰팡이병', '흰가루병')[j - 1])])
                    if q >= J.suspect_thr:
                        d['suspect'], d['p_s'] = ('잿빛곰팡이병', '흰가루병')[j - 1], q
                elif d['yolo_conf'] >= J.suspect_conf and p[CL.index('정상')] < J.suspect_nmax:
                    d['suspect'], d['p_s'] = d['yolo_cls'], d['yolo_conf']
            d['type_p'] = {'잿빛곰팡이병': round(float(t[0]), 3), '흰가루병': round(float(t[1]), 3)}
            typ = ('잿빛곰팡이병', '흰가루병')[int(t.argmax())] if max(x1 - x0, y1 - y0) >= J.type_min_px and t.max() >= J.type_conf else '병해'
            if d['cls'] != '정상':
                d['cls'] = typ
            elif d['suspect']:
                d['suspect'] = typ
        return dets

    def _track_fruits(self, frame, s):
        """공유 딸기 YOLO 에 이 세션 추적기를 끼워 넣고 추적 → 끝나면 추적기를 세션에 돌려 둠"""
        m = self.fruit
        pr = getattr(m, 'predictor', None)
        if pr is not None:
            pr.trackers = s.trackers  # 빈 목록이면 ultralytics 가 새 추적기를 만듦
        r = m.track(frame, conf=0.1, persist=True, tracker=self.tracker_yaml, imgsz=self.fruit_imgsz, iou=0.5, agnostic_nms=True,
                    verbose=False, device=0 if self.dev == 'cuda' else 'cpu')[0]
        s.trackers = m.predictor.trackers
        return r

    def inspect(self, frame_bgr, robot_id=None, task_id=None, camera='front', with_thumb=False):
        """사진 한 장 판정. 같은 (robot_id, camera) 는 같은 세션(추적·누적), task_id 가 바뀌거나 session_ttl_sec 동안 쉬면 새로 시작"""
        if camera not in self.cams:
            raise ValueError(f'설정에서 켜지 않은 카메라: {camera} (켜진 카메라 {list(self.cams)})')
        c = self.cams[camera]
        with self.lock:  # GPU 모델·추적기·세션 상태 갱신을 한 번에 한 호출만
            key = (robot_id, camera)
            s = self.sessions.get(key)
            if s is None or s.task != task_id or time.time() - s.t > self.ttl:
                p = SimpleNamespace(track_window=c.track_window, track_confirm=c.track_confirm, track_promote=c.track_promote,
                                    track_min_frames=min(c.track_min_frames, c.track_confirm), vel_hold_max=c.vel_hold_max, vel_decay=c.vel_decay)
                s = self.sessions[key] = _Session(task_id, p, self.fruit_conf)
                s.cluster_group = self.cluster_group
            s.t = time.time(); s.frames += 1
            t0 = time.time()
            dets = self._judge(frame_bgr, c)
            s._shift_all(*s._global_shift(frame_bgr))
            r = self._track_fruits(frame_bgr, s)
            fruits, lesions = s.process(frame_bgr, dets, r, self.ripeness)
            ms = (time.time() - t0) * 1000
            new = [a for a in s.alarms if a['seq'] > s.seq]
            if new:
                s.seq = max(a['seq'] for a in new)
            out = []
            for a in sorted(new, key=lambda a: a['seq']):
                b = a['box']
                ps = [d['p'] for d in dets if d['cls'] != '정상' and (_inside(((d['box'][0] + d['box'][2]) / 2, (d['box'][1] + d['box'][3]) / 2), b) or _iou(d['box'], b) > 0.3)]
                e = {'target': 'crop', 'kind': 'disease', 'score': round(max(ps), 3) if ps else None, 'disease': a['cls'], 'track': str(a['id']),
                     'on_fruit': not str(a['id']).startswith('L'), 'box': b, 'why': a['why']}
                if with_thumb:
                    e['thumb'] = a['thumb']
                out.append(e)
            seen = [t for t in s.tracks.values() if t['frames'] >= s.p.track_min_frames and t['maxc'] >= s.conf]
            counts = _ripeness_counts(seen, self.ripeness is not None)
            counts.update({
                'fruits_sick': sum(bool(t['alarm'] and 'seq' in t['alarm']) for t in seen), 'frames': s.frames})
        return {'detections': out, 'counts': counts, 'camera': camera, 'robot_id': robot_id, 'task_id': task_id, 'ms': round(ms, 1),
                'yolo': {'lesion_boxes': len(dets), 'fruit_boxes': len(fruits), 'pipeline': c.name, 'fruit_model': self.fruit_name, 'min_px': c.min_px}}

    def reset(self, robot_id=None, camera=None):
        """세션 지우기 (둘 다 None 이면 전부)"""
        with self.lock:
            for k in [k for k in self.sessions if (robot_id is None or k[0] == robot_id) and (camera is None or k[1] == camera)]:
                del self.sessions[k]

    def close(self):
        with self.lock:
            self.sessions.clear(); self.cams.clear(); self.fruit = None; self.ripeness = None
        if self.dev == 'cuda':
            self.torch.cuda.empty_cache()
