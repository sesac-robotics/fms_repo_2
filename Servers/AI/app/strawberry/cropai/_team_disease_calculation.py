"""Unmodified calculation functions extracted from robot/stream_server_v3.py.
See scripts/extract_disease.py and upstream source hash. No server globals execute.
"""
UPSTREAM_SHA256 = 'ad5702b8203c7dbdfdc0ebfc8f93f5ec08b01bff7457843abc6b12076b77aef4'

def crop_box(img, b, margin=0.15):
    H, W = img.shape[:2]
    x0, y0, x1, y1 = b
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    s = min(max(x1 - x0, y1 - y0) * (1 + 2 * margin), W, H)
    xa = int(np.clip(cx - s / 2, 0, W - s)); ya = int(np.clip(cy - s / 2, 0, H - s))
    return img[ya:ya + int(s), xa:xa + int(s)]

def _judge(frame):
    """→ dets: [{box, yolo_cls, yolo_conf, cls(최종), p, probs, v2_used}]"""
    dev = 0 if DEV == 'cuda' else 'cpu'
    rs = [YM.predict(frame, conf=args.conf, imgsz=sz, verbose=False, device=dev)[0] for sz in (args.imgsz, args.imgsz2) if sz]
    B = [b for r in rs for b in r.boxes]
    if len(rs) > 1 and B:  # 두 크기 결과 합치기: 클래스 무관 NMS (회귀 시험 dump_boxes.py 와 같은 방식)
        import torchvision
        keep = torchvision.ops.nms(torch.cat([b.xyxy for b in B]).float().cpu(), torch.cat([b.conf for b in B]).float().cpu(), 0.5).tolist()
        B = [B[i] for i in keep]
    dets = [{'box': [float(v) for v in b.xyxy[0].tolist()], 'yolo_cls': YOLO2CLS[int(b.cls)],
             'yolo_conf': float(b.conf)} for b in B]
    if dets:
        batch = np.stack([to_tensor(crop_box(frame, d['box'])) for d in dets])
        logits, _ = features(V2, batch, DEV)
        probs = torch.softmax(torch.as_tensor(logits).float(), 1).numpy()
        if V2B is not None:
            probs = (probs + torch.softmax(torch.as_tensor(features(V2B, batch, DEV)[0]).float(), 1).numpy()) / 2
        gi, pi = CLASSES.index('잿빛곰팡이병'), CLASSES.index('흰가루병')
        if TM is not None:
            tp = torch.softmax(torch.as_tensor(features(TM, batch, DEV)[0]).float(), 1).numpy()
        else:
            tp = probs[:, [gi, pi]] / np.maximum(probs[:, [gi, pi]].sum(1, keepdims=True), 1e-6)
        for d, p, t in zip(dets, probs, tp):
            k = int(p.argmax())
            d['probs'] = {c: round(float(x), 3) for c, x in zip(CLASSES, p)}
            x0, y0, x1, y1 = d['box']
            d['v2_used'] = max(x1 - x0, y1 - y0) >= args.v2_min_px
            if d['v2_used']:
                d['p'] = float(p[k])
                d['cls'] = CLASSES[k] if CLASSES[k] != '정상' and p[k] >= args.thr else '정상'
            else:  # 작은 박스: YOLO 확신도 충분 + ResNet 이 확실히 정상이라 하지 않을 때만 병해
                d['p'] = d['yolo_conf']
                ok = d['yolo_conf'] >= args.small_conf and p[CLASSES.index('정상')] < args.small_nmax
                d['cls'] = d['yolo_cls'] if ok else '정상'
            d['suspect'] = None  # 3단계 판정: 경보 기준(병해)은 못 넘었지만 느슨한 기준은 넘은 박스 → 의심 (경보 없음)
            if d['cls'] == '정상':
                if d['v2_used']:
                    j = 1 + int(np.argmax([p[CLASSES.index(c)] for c in ('잿빛곰팡이병', '흰가루병')]))
                    q = float(p[CLASSES.index(('잿빛곰팡이병', '흰가루병')[j - 1])])
                    if q >= args.suspect_thr:
                        d['suspect'], d['p_s'] = ('잿빛곰팡이병', '흰가루병')[j - 1], q
                elif d['yolo_conf'] >= args.suspect_conf and p[CLASSES.index('정상')] < args.suspect_nmax:
                    d['suspect'], d['p_s'] = d['yolo_cls'], d['yolo_conf']
            # 유무와 종류 분리: 병해(또는 의심)라도 박스가 작거나 종류 확률이 낮으면 '병해(종류 미확정)'
            d['type_p'] = {'잿빛곰팡이병': round(float(t[0]), 3), '흰가루병': round(float(t[1]), 3)}
            typ = ('잿빛곰팡이병', '흰가루병')[int(t.argmax())] if max(x1 - x0, y1 - y0) >= args.type_min_px and t.max() >= args.type_conf else '병해'
            if d['cls'] != '정상':
                d['cls'] = typ
            elif d['suspect']:
                d['suspect'] = typ
    return dets
