#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import hashlib
import os
import sys
import threading
import time

import numpy as np
import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import nanodet_hw as nh  # noqa: E402

# duong dan
DESKTOP = '/home/ubuntu/Desktop'
BIT_PATH = os.path.join(DESKTOP, 'camera_bd_wrapper', 'camera_bd_wrapper.bit')
HWH_PATH = os.path.splitext(BIT_PATH)[0] + '.hwh'
MODEL_DIR = os.path.join(DESKTOP, 'models')
DESC_PATH = os.path.join(MODEL_DIR, 'nanodet_desc.bin')
WEIGHTS_PATH = os.path.join(MODEL_DIR, 'nanodet_weights.bin')
META_PATH = os.path.join(MODEL_DIR, 'nanodet_meta.json')
BASELINE_MD5 = ''          # MD5 bitstream da kiem tra ('' = khong so sanh)

# thong so
W, H = 640, 480
CAM_INDEX = 0
WARMUP_FRAMES = 40
LOCK_CAMERA_AUTO = True    # tat tu chinh sang / can bang trang / lay net
WINDOW_NAME = 'KV260 Motion Detect'
LEARN_SHOW_S = 2.0         # thoi gian hien "DANG HOC NEN"
BTN_SHOW_S = 1.0           # thoi gian hien "+10%" / "-10%"
SCORE_THR = 0.5            # nguong diem manh (None = theo nanodet_meta.json)
SCORE_LOW = 0.25           # nguong diem yeu: chi giu vat da biet
NMS_IOU = None
MAX_DET = 32               # alarm_core nhan toi da 32 doi tuong / khung
# cau hinh alarm_core (CFG0..CFG3)
LEARN_FRAMES = 16          # so khung AI de hoc nen (anh + vat nen)
REF_MIN_HITS = 14          # vat nen gap >= 14/16 khung: on dinh
K_ON = 3                   # vat moi gap manh 3 khung lien tiep moi dat ten
K_OFF = 3                  # vat moi vang mat 3 khung lien tiep thi xoa
MISS_ON = 4                # vat nen vang mat >= 4 khung lien tiep: bi lay di
IOU_REF = 8                # IoU >= 8/16 voi vat nen -> thuoc nen
IOU_TRK = 5                # IoU >= 5/16 voi vi tri truoc -> cung 1 vat dang theo doi
BG_THR = 20                # tru nen: o thu nho lech nen > 20 muc xam (0..255) -> o doi
BG_NMIN = 1                # loc nhieu 3x3 (1 = khong loc)
BG_PERSIST = False         # True: o phai doi 2 khung lien tiep
OVL_SH = 3                 # dat ten khi >= 1/8 hop la o doi
LBL_WAIT = 6               # so khung AI cho dat ten, het thi UNIDENTIFIED
BULK_MMIO = True           # ghi anh thu nho bang MMIO.write(bytes)
DEBUG_DRAW_MASK = False    # True: to do cac o khac nen
NN_TIMEOUT_S = 2.0
ALARM_TIMEOUT_S = 0.05
STATS_EVERY_S = 10.0       # in toc do ra terminal (0 = tat)
DEBUG_DRAW_BOXES = False   # True: ve hop + ten lop
DEBUG_LOG = True           # True: ghi nhat ky vao debug_log/<ngay_gio>/
DEBUG_LOG_MAX_IMG = 400    # so anh chup toi da moi lan chay (~60 KB / anh)
CACHEABLE = False          # bo dem DDR khong qua cache

FONT = cv2.FONT_HERSHEY_SIMPLEX
WHITE = (255, 255, 255)
GREEN = (0, 255, 0)
RED = (0, 0, 255)
ORANGE = (0, 200, 255)
LIGHT_GRAY = (180, 180, 180)

# dia chi mac dinh neu .hwh khong co
NN_ACCEL_ADDR_DEFAULT = 0xA0000000
ALARM_ADDR_DEFAULT = 0xA0010000


# IP nanodet
class NnAccel:
    CTRL, STATUS, DESC_ADDR, DESC_COUNT, CYCLES, LAYER, ID, CONFIG = 0x00, 0x04, 0x08, 0x0C, 0x10, 0x14, 0x18, 0x1C
    ID_VALUE = 0x4E4E4131

    def __init__(self, mmio, allocate, meta, desc, wts):
        self.mmio = mmio
        self.meta = meta
        ident = mmio.read(self.ID)
        if ident != self.ID_VALUE:
            raise RuntimeError('nanodet: ID doc duoc 0x%08X (can 0x%08X)' % (ident, self.ID_VALUE))
        self.np_lanes = mmio.read(self.CONFIG) & 0xFF
        try:
            self.buf = allocate(shape=(meta['arena_size'],), dtype=np.uint8, cacheable=CACHEABLE)
        except TypeError:
            self.buf = allocate(shape=(meta['arena_size'],), dtype=np.uint8)
        self.phys = int(getattr(self.buf, 'device_address', 0) or getattr(self.buf, 'physical_address', 0))
        if self.phys + meta['arena_size'] > (1 << 32):
            raise RuntimeError('bo dem DDR nam tren 4 GB (0x%X) - descriptor chi chua dia chi 32 bit' % self.phys)
        nh.build_arena(meta, desc, wts, base_phys=self.phys, arena=self.buf)
        self.mem8 = self.buf.view(np.int8)
        lg = meta['input_lg']
        n = meta['input_H'] * meta['input_W'] * (1 << lg)
        self.inp = self.mem8[meta['input_off']:meta['input_off'] + n].reshape(
            meta['input_H'], meta['input_W'], 1 << lg)
        self.inp[...] = 0
        self.im2col = nh.Im2Col(meta['image_W'], meta['image_H'])
        self._flush()
        self.desc_phys = self.phys + meta['desc_off']
        self.last_cycles = 0

    def _flush(self):
        if hasattr(self.buf, 'flush'):
            self.buf.flush()

    def _invalidate(self):
        if hasattr(self.buf, 'invalidate'):
            self.buf.invalidate()

    def run(self, bgr):
        """Chay mang tren PL cho 1 anh, tra ve (t_pre, t_pl)."""
        t0 = time.perf_counter()
        self.im2col.fill(bgr, self.inp)
        self._flush()
        t1 = time.perf_counter()
        m = self.mmio
        m.write(self.DESC_ADDR, self.desc_phys & 0xFFFFFFFF)
        m.write(self.DESC_COUNT, self.meta['n_desc'])
        m.write(self.CTRL, 1)
        deadline = t1 + NN_TIMEOUT_S
        while True:
            st = m.read(self.STATUS)
            if (st & 0x3) == 0x2:          # busy = 0, done = 1
                break
            if time.perf_counter() > deadline:
                raise TimeoutError('nanodet khong xong sau %.1f s (lop %d)' % (NN_TIMEOUT_S, m.read(self.LAYER)))
            time.sleep(0.0005)
        self.last_cycles = m.read(self.CYCLES)
        self._invalidate()
        return t1 - t0, time.perf_counter() - t1

    def detect(self, score_thr, nms_iou):
        return nh.detect(self.meta, self.mem8, score_thr, nms_iou, max_det=MAX_DET)

    def close(self):
        try:
            self.buf.freebuffer()
        except Exception:
            pass


# IP alarm_core
class AlarmCore:
    ID, CTRL, STATUS, AREA, NDET, CFG0, CFG1, COUNTS = 0x000, 0x004, 0x008, 0x00C, 0x010, 0x014, 0x018, 0x01C
    CFG2, CFG3, VER, DET, BITMAP, FRAME = 0x020, 0x024, 0x028, 0x100, 0x1000, 0x8000
    ID_VALUE = 0x414C524D
    VER_VALUE = 0x00020000

    def __init__(self, mmio):
        self.mmio = mmio
        ident = mmio.read(self.ID)
        if ident != self.ID_VALUE:
            raise RuntimeError('alarm_core: ID doc duoc 0x%08X (can 0x%08X)' % (ident, self.ID_VALUE))
        ver = mmio.read(self.VER)
        if ver != self.VER_VALUE:
            raise RuntimeError('alarm_core: phien ban 0x%08X - bitstream cu, can ban co tru nen (0x%08X)'
                               % (ver, self.VER_VALUE))
        self.bulk = BULK_MMIO

    def configure(self, unk_code):
        m = self.mmio
        m.write(self.CFG0, (LEARN_FRAMES & 0xFF) | ((REF_MIN_HITS & 0xFF) << 8) | ((K_ON & 0xF) << 16)
                | ((K_OFF & 0xF) << 20) | ((MISS_ON & 0xF) << 24))
        m.write(self.CFG1, (IOU_REF & 0x1F) | ((IOU_TRK & 0x1F) << 8))
        m.write(self.CFG2, (BG_THR & 0xFF) | ((BG_NMIN & 0xF) << 8) | (int(BG_PERSIST) << 12)
                | ((OVL_SH & 0xF) << 16) | ((LBL_WAIT & 0xFF) << 24))
        m.write(self.CFG3, unk_code & 0x7F)

    def relearn(self):
        self.mmio.write(self.CTRL, 0x2)

    def write_thumb(self, thumb):
        """Ghi anh xam 160x120 vao RAM anh cua alarm_core."""
        words = np.ascontiguousarray(thumb, np.uint8).reshape(-1).view('<u4')
        if self.bulk:
            self.mmio.write(self.FRAME, words.tobytes())
        else:
            for i, w in enumerate(words.tolist()):
                self.mmio.write(self.FRAME + 4 * i, w)

    def process(self, cells, keys, codes, weak):
        """Ghi danh sach doi tuong cua 1 khung va cho alarm_core xu ly xong."""
        m = self.mmio
        n = min(len(cells), MAX_DET)
        for i in range(n):
            x1, y1, x2, y2 = (int(v) for v in cells[i])
            m.write(self.DET + 8 * i, x1 | (y1 << 8) | (x2 << 16) | (y2 << 24))
            m.write(self.DET + 8 * i + 4, (int(keys[i]) & 0xFF) | ((int(codes[i]) & 0x7F) << 8)
                    | ((int(weak[i]) & 1) << 15))
        m.write(self.NDET, n)
        cnt0 = m.read(self.COUNTS) >> 16
        m.write(self.CTRL, 0x1)
        deadline = time.perf_counter() + ALARM_TIMEOUT_S
        while time.perf_counter() < deadline:
            if (m.read(self.STATUS) & 0x1) == 0 and (m.read(self.COUNTS) >> 16) != cnt0:
                return True
        return False

    def status(self):
        s = self.mmio.read(self.STATUS)
        return dict(busy=s & 1, warning=(s >> 2) & 1, learning=(s >> 3) & 1, blink=(s >> 4) & 1,
                    armed=(s >> 5) & 1, level=(s >> 8) & 0xF, learn_seq=(s >> 12) & 0xFF,
                    combo=(s >> 20) & 1, label=(s >> 24) & 0x7F)

    def area(self):
        a = self.mmio.read(self.AREA)
        return a & 0xFFFF, a >> 16

    def read_mask(self):
        """Ban do o khac nen (120, 160)."""
        w = np.array([self.mmio.read(self.BITMAP + 32 * r + 4 * k) for r in range(120) for k in range(5)],
                     np.uint32).reshape(120, 5)
        bits = np.unpackbits(w.view(np.uint8).reshape(120, 20), axis=1, bitorder='little')
        return bits.astype(bool)


# luong AI: camera -> nanodet -> giai ma -> alarm_core
class AiWorker(threading.Thread):
    def __init__(self, nn, alarm, meta):
        super().__init__(daemon=True)
        self.nn, self.alarm, self.meta = nn, alarm, meta
        self.score_thr = SCORE_THR if SCORE_THR is not None else meta.get('score_thr', 0.35)
        self.nms_iou = NMS_IOU if NMS_IOU is not None else meta.get('nms_iou', 0.6)
        names = meta.get('class_names') or ['lop%d' % i for i in range(meta['num_classes'])]
        self.names = names
        self.texts = nh.label_texts(meta)                   # ma nhan -> chu hien thi
        codes = meta.get('label_codes') or nh.label_table(names)[0]
        self.codes = np.array(codes, np.int32)
        self.cv = threading.Condition()
        self.frame = None
        self.stop_flag = False
        self.n_frames = 0
        self.t_pre = self.t_pl = self.t_post = 0.0
        self.last_dets = None
        self.error = None
        self.log = None                                    # DebugLog (DEBUG_LOG = True)

    def submit(self, frame):
        with self.cv:
            self.frame = frame
            self.cv.notify()

    def stop(self):
        with self.cv:
            self.stop_flag = True
            self.cv.notify()

    def run(self):
        while True:
            with self.cv:
                while self.frame is None and not self.stop_flag:
                    self.cv.wait(0.5)
                if self.stop_flag:
                    return
                frame, self.frame = self.frame, None
            try:
                t_pre, t_pl = self.nn.run(frame)
                t0 = time.perf_counter()
                boxes, scores, classes = self.nn.detect(min(SCORE_LOW, self.score_thr), self.nms_iou)
                cells = nh.boxes_to_cells(boxes, W, H) if len(boxes) else np.zeros((0, 4), np.int32)
                codes = self.codes[classes] if len(classes) else np.zeros(0, np.int32)
                weak = (scores < self.score_thr).astype(np.int32)
                thumb = cv2.resize(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), (160, 120), interpolation=cv2.INTER_AREA)
                self.alarm.write_thumb(thumb)
                self.alarm.process(cells, classes, codes, weak)
                self.t_post += time.perf_counter() - t0
                self.t_pre += t_pre
                self.t_pl += t_pl
                self.n_frames += 1
                strong = scores >= self.score_thr
                self.last_dets = (boxes[strong], scores[strong], classes[strong])
                if self.log is not None:
                    try:
                        self.log.frame(frame, self.alarm, boxes, scores, classes)
                    except Exception as e:                  # loi nhat ky: tat ghi, he thong van chay
                        print('[NHAT KY] Loi, tat ghi nhat ky: %s' % e)
                        self.log = None
                if self.error is not None:
                    print('[AI] Da chay lai binh thuong.')
                    self.error = None
            except Exception as e:      # PL loi: bao 1 lan, van chay man hinh
                if self.error is None:
                    print('[AI LOI] %s' % e)
                self.error = e
                time.sleep(0.2)

    def take_stats(self):
        n = self.n_frames
        r = (n, self.t_pre, self.t_pl, self.t_post)
        self.n_frames = 0
        self.t_pre = self.t_pl = self.t_post = 0.0
        return r


# nhat ky go loi
class DebugLog:
    """Ghi moi khung AI vao csv, chup anh khi co su kien."""

    def __init__(self, names, texts, score_thr):
        self.names, self.texts, self.thr = names, texts, score_thr
        self.dir = os.path.join(HERE, 'debug_log', time.strftime('%Y%m%d_%H%M%S'))
        os.makedirs(self.dir, exist_ok=True)
        with open(os.path.join(self.dir, 'cau_hinh.txt'), 'w') as f:
            for k in ('SCORE_THR', 'SCORE_LOW', 'LEARN_FRAMES', 'REF_MIN_HITS', 'K_ON', 'K_OFF', 'MISS_ON', 'IOU_REF',
                      'IOU_TRK', 'BG_THR', 'BG_NMIN', 'BG_PERSIST', 'OVL_SH', 'LBL_WAIT', 'LOCK_CAMERA_AUTO'):
                f.write('%s = %s\n' % (k, globals().get(k)))
            f.write('score_thr dang dung = %.2f\n' % score_thr)
            f.write('ten: %s\n' % ', '.join('%d=%s' % kv for kv in sorted(texts.items())))
        self.csv = open(os.path.join(self.dir, 'khung_ai.csv'), 'w', buffering=1)
        self.csv.write('t_s,khung,nguong_pct,dien_tich_o,dien_tich_pct,canh_bao,ten,dang_hoc,so_vat_nen,'
                       'so_vat_theo_doi,su_kien,doi_tuong (lop:diem@x1,y1,x2,y2; yeu = diem < score_thr)\n')
        self.t0 = time.monotonic()
        self.k = 0
        self.n_img = 0
        self.prev_warn, self.prev_label, self.prev_learn = 0, 0, None
        self.warn_k = 0

    def frame(self, frame, alarm, boxes, scores, classes):
        self.k += 1
        st = alarm.status()
        area, _ = alarm.area()
        c = alarm.mmio.read(alarm.COUNTS)
        n_ref, n_trk = c & 0x3F, (c >> 8) & 0x3F
        ev = []
        if self.prev_learn == 1 and st['learning'] == 0:
            ev.append('hoc_xong')
        if st['warning'] and not self.prev_warn:
            ev.append('bat_canh_bao')
            self.warn_k = 0
        elif st['warning'] and st['label'] != self.prev_label:
            ev.append('doi_ten')
        if not st['warning'] and self.prev_warn:
            ev.append('tat_canh_bao')
        if st['warning']:
            self.warn_k += 1
            if not ev and self.warn_k <= 6:
                ev.append('canh_bao_k%d' % self.warn_k)
        name = self.texts.get(st['label'], nh.UNK_TEXT) if st['label'] else ''
        dets = []
        for b, sc, cl in zip(boxes, scores, classes):
            x1, y1, x2, y2 = (int(v) for v in b)
            n = self.names[cl] if cl < len(self.names) else str(cl)
            dets.append('%s:%.2f%s@%d,%d,%d,%d' % (n, sc, '' if sc >= self.thr else '(yeu)', x1, y1, x2, y2))
        self.csv.write('%.2f,%d,%d,%d,%.1f,%d,%s,%d,%d,%d,%s,"%s"\n' % (
            time.monotonic() - self.t0, self.k, st['level'] * 10, area, 100.0 * area / 19200, st['warning'], name,
            st['learning'], n_ref, n_trk, '+'.join(ev), '; '.join(dets)))
        if ev and self.n_img < DEBUG_LOG_MAX_IMG:
            self.snapshot(frame, alarm, st, area, n_ref, n_trk, name, '+'.join(ev), boxes, scores, classes)
        self.prev_warn, self.prev_label, self.prev_learn = st['warning'], st['label'], st['learning']

    def snapshot(self, frame, alarm, st, area, n_ref, n_trk, name, ev, boxes, scores, classes):
        img = frame.copy()
        mask = alarm.read_mask()
        big = cv2.resize(mask.astype(np.uint8), (W, H), interpolation=cv2.INTER_NEAREST).astype(bool)
        img[big] = (0.6 * img[big] + np.array([0, 0, 100])).astype(np.uint8)
        for b, sc, cl in zip(boxes, scores, classes):
            x1, y1, x2, y2 = (int(v) for v in b)
            col = (0, 255, 0) if sc >= self.thr else (0, 255, 255)        # xanh = manh, vang = yeu
            cv2.rectangle(img, (x1, y1), (x2, y2), col, 2)
            n = self.names[cl] if cl < len(self.names) else str(cl)
            cv2.putText(img, '%s %.2f' % (n, sc), (x1 + 2, max(14, y1 + 14)), FONT, 0.5, col, 1, cv2.LINE_AA)
        lines = ['khung %d  %s' % (self.k, ev),
                 'THR %d%%  dien tich %.1f%%  canh bao %d  ten: %s' % (st['level'] * 10, 100.0 * area / 19200,
                                                                    st['warning'], name or '-'),
                 'vat nen %d  vat dang theo doi %d  (xanh = manh >= %.2f, vang = yeu)' % (n_ref, n_trk, self.thr)]
        for i, t in enumerate(lines):
            cv2.putText(img, t, (6, 18 + 18 * i), FONT, 0.5, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(img, t, (6, 18 + 18 * i), FONT, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
        fn = 'k%05d_%s%s.jpg' % (self.k, ev.replace('+', '_'), ('_' + name.replace(' ', '_')) if name else '')
        cv2.imwrite(os.path.join(self.dir, fn), img, [cv2.IMWRITE_JPEG_QUALITY, 85])
        self.n_img += 1

    def close(self):
        try:
            self.csv.close()
        except Exception:
            pass


# nap phan cung va model
def md5_file(path):
    h = hashlib.md5()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def check_files():
    for p in (BIT_PATH, HWH_PATH, DESC_PATH, WEIGHTS_PATH, META_PATH):
        if not os.path.isfile(p):
            print('[LOI] Khong tim thay file: %s' % p)
            sys.exit(1)
    md5 = md5_file(BIT_PATH)
    print('MD5 bitstream: %s' % md5)
    if BASELINE_MD5 and md5 != BASELINE_MD5:
        print('[CHU Y] MD5 KHAC ban baseline (%s)' % BASELINE_MD5)
    with open(HWH_PATH, 'r', errors='ignore') as f:
        hwh = f.read()
    if ('nanodet' not in hwh and 'nn_accel' not in hwh) or 'alarm_core' not in hwh:
        print('[LOI] File .hwh KHONG PHAI thiet ke nanodet (hoac nn_accel) + alarm_core.')
        sys.exit(1)


def find_ip(ip_dict, key, default_addr):
    for name, ip in ip_dict.items():
        t = str(ip.get('type', '')) + ' ' + name
        if key in t:
            return name, int(ip['phys_addr']), int(ip.get('addr_range', 0x10000))
    return key + '(mac dinh)', default_addr, 0x10000


def patched_ip_to_topology(mem_dict):
    """Thay _ip_to_topology cua PYNQ 3.0.1: luon co vung PSDDR cho pynq.allocate."""
    topology = {"m_mem_data": [{"m_type": "MEM_DDR4", "m_used": 1, "m_sizeKB": 256 * 1024,
                                "m_tag": "PSDDR", "m_base_address": 0}]}
    for k, v in mem_dict.items():
        v["xrt_mem_idx"] = len(topology["m_mem_data"])
        if not v.get("dfx"):
            base = v.get("phys_addr")
            if base is None:
                base = v.get("base_address", 0)
            size = v.get("addr_range")
            if size is None:
                size = v.get("size", 256 * 1024 * 1024)
            topology["m_mem_data"].append({"m_type": "MEM_DDR4", "m_used": 1, "m_sizeKB": size // 1024,
                                           "m_tag": 'MIG%d' % len(topology["m_mem_data"]),
                                           "m_base_address": base})
    topology["m_count"] = len(topology["m_mem_data"])
    return {"mem_topology": topology}


def load_hardware():
    from pynq import Overlay, MMIO, allocate
    try:
        import pynq.pl_server.embedded_device as embedded_device
        embedded_device._ip_to_topology = patched_ip_to_topology
    except Exception as e:                       # PYNQ khac phien ban
        print('[CHU Y] Khong va duoc _ip_to_topology: %s' % e)
    try:
        ol = Overlay(BIT_PATH)
    except Exception as e:
        print('[CHU Y] Nap bitstream that bai: %s -> dung PL san co (hay chay bang sudo).' % e)
        ol = Overlay(BIT_PATH, download=False)
    ip_dict = getattr(ol, 'ip_dict', {}) or {}
    n1, a1, r1 = find_ip(ip_dict, 'nanodet', NN_ACCEL_ADDR_DEFAULT)
    if n1.endswith('(mac dinh)'):
        n1, a1, r1 = find_ip(ip_dict, 'nn_accel', NN_ACCEL_ADDR_DEFAULT)  # bitstream cu
    n2, a2, r2 = find_ip(ip_dict, 'alarm_core', ALARM_ADDR_DEFAULT)
    print('nanodet    : %s @ 0x%08X' % (n1, a1))
    print('alarm_core : %s @ 0x%08X' % (n2, a2))
    return ol, MMIO(a1, r1), MMIO(a2, r2), allocate


def load_model():
    meta, desc, wts = nh.load_model_files(META_PATH, DESC_PATH, WEIGHTS_PATH)
    if (meta['image_W'], meta['image_H']) != (W, H):
        print('[LOI] Model bien dich cho %dx%d, can %dx%d' % (meta['image_W'], meta['image_H'], W, H))
        sys.exit(1)
    names = meta.get('class_names') or []
    print('[OK] Da nap model NanoDet-Plus: %d lop %s, %d lop mang, arena %.1f MB'
          % (meta['num_classes'], names, meta['n_desc'], meta['arena_size'] / 1e6))
    return meta, desc, wts


# camera va hien thi
def open_camera():
    cap = cv2.VideoCapture(CAM_INDEX, cv2.CAP_V4L2)
    if not cap.isOpened():
        cap = cv2.VideoCapture(CAM_INDEX)
    if not cap.isOpened():
        print('[LOI] Khong mo duoc camera %d.' % CAM_INDEX)
        sys.exit(1)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, W)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, H)
    print('Dang lam nong camera (%d khung hinh)...' % WARMUP_FRAMES)
    got = 0
    for _ in range(WARMUP_FRAMES):
        ok, _f = cap.read()
        got += int(ok)
    if got == 0:
        print('[LOI] Camera khong tra ve khung hinh nao.')
        cap.release()
        sys.exit(1)
    if LOCK_CAMERA_AUTO:
        cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)
        cap.set(cv2.CAP_PROP_AUTO_WB, 0)
        cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)      # V4L2: 1 = chinh tay (giu muc hien tai)
    return cap


def read_frame(cap):
    ok, frame = cap.read()
    if not ok or frame is None:
        return None
    if frame.shape[1] != W or frame.shape[0] != H:
        frame = cv2.resize(frame, (W, H))
    return frame


def put_center(img, text, color, scale, thick, y=240):
    (tw, _th), _ = cv2.getTextSize(text, FONT, scale, thick)
    x = max(5, W // 2 - tw // 2)
    cv2.putText(img, text, (x, y), FONT, scale, color, thick, cv2.LINE_AA)


def put_center_fit(img, text, color, scale, thick, y=240, max_w=W - 20):
    while scale > 0.5 and cv2.getTextSize(text, FONT, scale, thick)[0][0] > max_w:
        scale -= 0.05
    put_center(img, text, color, scale, thick, y)


def draw(frame, st, now, t_start, btn_msg, btn_until, dets, names, texts, mask=None):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    img = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
    if mask is not None:
        big = cv2.resize(mask.astype(np.uint8), (W, H), interpolation=cv2.INTER_NEAREST).astype(bool)
        img[big] = (0.5 * img[big] + np.array([0, 0, 127])).astype(np.uint8)
    if DEBUG_DRAW_BOXES and dets is not None:
        for b, s, c in zip(*dets):
            x1, y1, x2, y2 = (int(v) for v in b)
            cv2.rectangle(img, (x1, y1), (x2, y2), (255, 200, 0), 1)
            cv2.putText(img, '%s %.2f' % (names[c] if c < len(names) else c, s), (x1 + 2, max(12, y1 + 12)),
                        FONT, 0.4, (255, 200, 0), 1, cv2.LINE_AA)
    # chu luon hien
    cv2.putText(img, 'SYSTEM MONITOR', (10, 30), FONT, 0.7, WHITE, 2, cv2.LINE_AA)
    cv2.putText(img, 'THR: %d%%' % (st['level'] * 10), (W - 160, 30), FONT, 0.7, WHITE, 2, cv2.LINE_AA)
    cv2.putText(img, 'GIU 2 NUT 1.5s = HOC LAI NEN', (10, H - 15), FONT, 0.5, LIGHT_GRAY, 1, cv2.LINE_AA)
    # vung giua: 1 thong bao theo thu tu uu tien
    if now < btn_until:
        put_center(img, btn_msg, WHITE, 1.4, 3)
    elif now - t_start < LEARN_SHOW_S:
        put_center(img, 'DANG HOC NEN - GIU YEN', GREEN, 0.9, 2)
    elif st['warning']:
        if st['label'] != 0:
            put_center_fit(img, 'WARNING: ' + texts.get(st['label'], nh.UNK_TEXT), RED, 1.1, 3)
        else:                                   # da vuot nguong, NanoDet chua dat ten
            put_center(img, 'WARNING', RED, 1.4, 3)
            cv2.putText(img, 'CNN dang nhan dien...', (W // 2 - 105, H // 2 + 35), FONT, 0.6, ORANGE, 2,
                        cv2.LINE_AA)
    return img


# chuong trinh chinh
def main():
    check_files()
    meta, desc, wts = load_model()
    ol, mmio_nn, mmio_al, allocate = load_hardware()
    nn = NnAccel(mmio_nn, allocate, meta, desc, wts)
    print('nanodet: %d diem anh song song, bo dem DDR 0x%08X' % (nn.np_lanes, nn.phys))
    alarm = AlarmCore(mmio_al)
    cap = open_camera()
    worker = AiWorker(nn, alarm, meta)
    if DEBUG_LOG:
        worker.log = DebugLog(worker.names, worker.texts, worker.score_thr)
        print('[NHAT KY] Ghi vao %s' % worker.log.dir)
    try:
        frame = read_frame(cap)
        if frame is None:
            print('[LOI] Camera khong tra ve khung hinh nao.')
            return
        alarm.configure(int(meta.get('unk_code', nh.UNK_CODE)))
        print('Ten hien thi: ' + ', '.join('%d=%s' % kv for kv in sorted(worker.texts.items())))
        alarm.relearn()                      # hoc trang thai tham chieu tu canh hien tai
        worker.start()
        worker.submit(frame)
        print('=== HE THONG BAT DAU CHAY (Bam ESC de thoat) ===')
        print('Giu yen canh vat cho toi khi den LED het nhay.')
        cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_AUTOSIZE)
        t_start = time.monotonic()
        prev_level = alarm.status()['level']
        btn_msg, btn_until = '', 0.0
        prev_warn, prev_seq, prev_label = 0, None, 0
        t_stat = time.monotonic()
        n_disp = 0
        while True:
            frame = read_frame(cap)
            if frame is None:
                print('[LOI] Mat khung hinh tu camera.')
                break
            worker.submit(frame)
            now = time.monotonic()
            st = alarm.status()
            if st['level'] != prev_level:
                d = (st['level'] - prev_level) * 10
                btn_msg = '+%d%%' % d if d > 0 else '%d%%' % d
                btn_until = now + BTN_SHOW_S
                prev_level = st['level']
            if prev_seq is not None and st['learn_seq'] != prev_seq:
                print('[NUT] Hoc lai trang thai tham chieu (lan %d).' % st['learn_seq'])
            prev_seq = st['learn_seq']
            if st['warning'] and (not prev_warn or st['label'] != prev_label):
                area, thr = alarm.area()
                name = worker.texts.get(st['label'], nh.UNK_TEXT) if st['label'] else '(dang nhan dien)'
                print('[CANH BAO] WARNING: %s - dien tich %.1f%% (nguong %d%%)'
                      % (name, 100.0 * area / 19200, st['level'] * 10))
            prev_warn, prev_label = st['warning'], st['label']
            mask = alarm.read_mask() if DEBUG_DRAW_MASK else None
            img = draw(frame, st, now, t_start, btn_msg, btn_until, worker.last_dets, worker.names, worker.texts, mask)
            cv2.imshow(WINDOW_NAME, img)
            n_disp += 1
            if (cv2.waitKey(1) & 0xFF) == 27:
                break
            if STATS_EVERY_S and now - t_stat >= STATS_EVERY_S:
                n, tp, tl, tq = worker.take_stats()
                dt = now - t_stat
                if n:
                    print('[TOC DO] hien thi %.1f khung/s | AI %.1f khung/s: tien xu ly %.1f ms, PL %.1f ms '
                          '(%d chu ky), hau xu ly %.1f ms' % (n_disp / dt, n / dt, 1e3 * tp / n, 1e3 * tl / n,
                                                             nn.last_cycles, 1e3 * tq / n))
                t_stat, n_disp = now, 0
    finally:
        worker.stop()
        if worker.is_alive():
            worker.join(timeout=3.0)
        cap.release()
        cv2.destroyAllWindows()
        nn.close()
        if worker.log is not None:
            worker.log.close()
        print('Da thoat va giai phong camera.')


if __name__ == '__main__':
    main()
