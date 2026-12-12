# -*- coding: utf-8 -*-
import json
import struct

import numpy as np

# ma phep toan va descriptor
OP_PW = 0   # tich chap 1x1 (pointwise)
OP_DW = 1   # tich chap theo chieu sau KxK (hoac gop cuc dai)
OP_EW = 2   # cong phan tu / sao chep / lay mau tang

DESC_WORDS = 32
DESC_BYTES = DESC_WORDS * 4          # 128 byte = 8 beat AXI 128 bit
BEAT = 16                            # 1 beat AXI = 16 byte

# LeakyReLU: do doc 13/128
LEAKY_NUM = 13
LEAKY_SH = 7

# cac tu dia chi can cong dia chi vat ly cua arena
RELOC_WORDS = (4, 7, 10, 13)


def pack_desc(d):
    """d: dict -> 128 byte."""
    w = [0] * DESC_WORDS
    w[0] = (d['op'] & 0xF) | (int(d.get('relu', 0)) << 4) | (int(d.get('maxmode', 0)) << 5) \
        | (int(d.get('up', 0)) << 6) | (int(d.get('hasB', 0)) << 7) \
        | ((d.get('K', 1) & 0xF) << 8) | ((d.get('stride', 1) & 0x3) << 12) \
        | (int(d.get('leaky', 0)) << 14)
    w[1] = (d['inW'] & 0xFFFF) | ((d['inH'] & 0xFFFF) << 16)
    w[2] = (d['outW'] & 0xFFFF) | ((d['outH'] & 0xFFFF) << 16)
    w[3] = (d['Cin'] & 0xFFFF) | ((d['Cout'] & 0xFFFF) << 16)
    w[4] = d.get('A_base', 0) & 0xFFFFFFFF
    w[5] = d.get('A_lg', 4) & 0xF
    w[6] = d.get('A_off', 0) & 0xFFFF
    w[7] = d.get('B_base', 0) & 0xFFFFFFFF
    w[8] = d.get('B_lg', 4) & 0xF
    w[9] = d.get('B_off', 0) & 0xFFFF
    w[10] = d.get('O_base', 0) & 0xFFFFFFFF
    w[11] = d.get('O_lg', 4) & 0xF
    w[12] = (d.get('O_off', 0) & 0xFFFF) | ((d.get('O_step', 1) & 0x3) << 16)
    w[13] = d.get('W_base', 0) & 0xFFFFFFFF
    w[14] = (d.get('shA', 0) & 0x1F) | ((d.get('shB', 0) & 0x1F) << 8) | ((d.get('shO', 0) & 0x1F) << 16)
    w[15] = d.get('tag', 0) & 0xFFFFFFFF
    return struct.pack('<%dI' % DESC_WORDS, *w)


def unpack_desc(b):
    w = struct.unpack('<%dI' % DESC_WORDS, bytes(b[:DESC_BYTES]))
    return dict(
        op=w[0] & 0xF, relu=(w[0] >> 4) & 1, maxmode=(w[0] >> 5) & 1, up=(w[0] >> 6) & 1,
        hasB=(w[0] >> 7) & 1, K=(w[0] >> 8) & 0xF, stride=(w[0] >> 12) & 3, leaky=(w[0] >> 14) & 1,
        inW=w[1] & 0xFFFF, inH=w[1] >> 16, outW=w[2] & 0xFFFF, outH=w[2] >> 16,
        Cin=w[3] & 0xFFFF, Cout=w[3] >> 16,
        A_base=w[4], A_lg=w[5] & 0xF, A_off=w[6] & 0xFFFF,
        B_base=w[7], B_lg=w[8] & 0xF, B_off=w[9] & 0xFFFF,
        O_base=w[10], O_lg=w[11] & 0xF, O_off=w[12] & 0xFFFF, O_step=(w[12] >> 16) & 3,
        W_base=w[13], shA=w[14] & 0x1F, shB=(w[14] >> 8) & 0x1F, shO=(w[14] >> 16) & 0x1F,
        tag=w[15])


def relocate_descs(desc_blob, base_phys):
    """Cong dia chi vat ly cua arena vao 4 truong dia chi cua moi descriptor."""
    a = np.frombuffer(bytes(desc_blob), dtype='<u4').copy().reshape(-1, DESC_WORDS)
    for k in RELOC_WORDS:
        a[:, k] = (a[:, k].astype(np.uint64) + np.uint64(base_phys)) & np.uint64(0xFFFFFFFF)
    return a.astype('<u4').tobytes()


# bo cuc trong so
def ngroups(c):
    return (c + 15) // 16


def pack_bias_shift(bias_q, shift):
    """Moi nhom 16 kenh: 1 beat so bit dich + 4 beat bias int32."""
    cout = len(bias_q)
    ng = ngroups(cout)
    out = bytearray()
    for g in range(ng):
        sh = np.zeros(16, np.uint8)
        bs = np.zeros(16, np.int32)
        n = min(16, cout - 16 * g)
        sh[:n] = shift[16 * g:16 * g + n]
        bs[:n] = bias_q[16 * g:16 * g + n]
        out += sh.tobytes()
        out += bs.astype('<i4').tobytes()
    return bytes(out)


def pack_pw_weights(wq, bias_q, shift):
    """wq: int8 [Cout, Cin]."""
    cout, cin = wq.shape
    ng = ngroups(cout)
    out = bytearray(pack_bias_shift(bias_q, shift))
    wp = np.zeros((ng * 16, cin), np.int8)
    wp[:cout] = wq
    # beat (g, c): byte k = w[16g+k][c]
    arr = wp.reshape(ng, 16, cin).transpose(0, 2, 1)   # [g][c][k]
    out += arr.astype(np.int8).tobytes()
    return bytes(out)


def pack_dw_weights(wq, bias_q, shift, K):
    """wq: int8 [C, K, K]."""
    c = wq.shape[0]
    ng = ngroups(c)
    out = bytearray(pack_bias_shift(bias_q, shift))
    wp = np.zeros((ng * 16, K, K), np.int8)
    wp[:c] = wq
    arr = wp.reshape(ng, 16, K, K).transpose(0, 2, 3, 1)  # [g][r][c][k]
    out += arr.astype(np.int8).tobytes()
    return bytes(out)


def pw_blob_size(cin, cout):
    ng = ngroups(cout)
    return (ng * 5 + ng * cin) * BEAT


def dw_blob_size(c, K):
    ng = ngroups(c)
    return (ng * 5 + ng * K * K) * BEAT


def _read_bias_shift(mem, base, cout):
    ng = ngroups(cout)
    raw = np.frombuffer(mem, dtype=np.uint8, count=ng * 5 * BEAT, offset=base).reshape(ng, 5, BEAT)
    sh = raw[:, 0, :].reshape(-1)[:cout].astype(np.int64) & 0x1F
    bias = raw[:, 1:, :].copy().view('<i4').reshape(-1)[:cout].astype(np.int64)
    return bias, sh, base + ng * 5 * BEAT


# phep tinh so nguyen nhu phan cung
def rnd_shift(v, sh):
    """Dich phai co lam tron (cong 2^(sh-1) roi dich so hoc). sh=0 -> giu nguyen."""
    v = np.asarray(v, dtype=np.int64)
    sh = np.asarray(sh, dtype=np.int64)
    half = np.where(sh > 0, np.left_shift(np.int64(1), np.maximum(sh - 1, 0)), 0)
    return np.right_shift(v + half, sh)


def requant(v, sh, relu, leaky=0):
    """Luong tu hoa lai ve int8 (nhu nnd_requant tren PL)."""
    v = np.asarray(v, dtype=np.int64)
    if relu and leaky:
        sh = np.asarray(sh, dtype=np.int64)
        y = np.where(v < 0, rnd_shift(v * LEAKY_NUM, sh + LEAKY_SH), rnd_shift(v, sh))
    else:
        y = rnd_shift(v, sh)
        if relu:
            y = np.maximum(y, 0)
    return np.clip(y, -128, 127).astype(np.int8)


def _view_in(mem, base, lg, off, npix, c):
    """Doc tensor (npix, c) int8 tai base + p*2^lg + off + ch."""
    m8 = np.frombuffer(mem, dtype=np.int8)
    st = 1 << lg
    a = np.lib.stride_tricks.as_strided(m8[base + off:], shape=(npix, c), strides=(st, 1))
    return a.astype(np.int64)


def _write_out(mem, base, lg, off, step, y):
    """Ghi y (npix, c) vao base + p*2^lg + off + ch*step."""
    m8 = np.frombuffer(mem, dtype=np.int8)
    npix, c = y.shape
    st = 1 << lg
    v = np.lib.stride_tricks.as_strided(m8[base + off:], shape=(npix, c), strides=(st, step), writeable=True)
    v[...] = y


def exec_desc(mem, d):
    """Thuc thi 1 descriptor tren mang bytearray mem (dia chi tuyet doi = chi so trong mem)."""
    op = d['op']
    if op == OP_PW:
        cin, cout = d['Cin'], d['Cout']
        npix = d['inW'] * d['inH']
        x = _view_in(mem, d['A_base'], d['A_lg'], d['A_off'], npix, cin)
        bias, sh, wb = _read_bias_shift(mem, d['W_base'], cout)
        ng = ngroups(cout)
        w = np.frombuffer(mem, dtype=np.int8, count=ng * cin * BEAT, offset=wb).reshape(ng, cin, 16)
        w = w.transpose(0, 2, 1).reshape(ng * 16, cin)[:cout].astype(np.int64)
        acc = x @ w.T
        y = requant(acc + bias[None, :], sh[None, :], d['relu'], d['leaky'])
        _write_out(mem, d['O_base'], d['O_lg'], d['O_off'], d['O_step'], y)
    elif op == OP_DW:
        c = d['Cin']
        H, W, Ho, Wo, K, s = d['inH'], d['inW'], d['outH'], d['outW'], d['K'], d['stride']
        p = K // 2
        x = _view_in(mem, d['A_base'], d['A_lg'], d['A_off'], H * W, c).reshape(H, W, c)
        if d['maxmode']:
            xp = np.full((H + 2 * p + s, W + 2 * p + s, c), -129, np.int64)
        else:
            xp = np.zeros((H + 2 * p + s, W + 2 * p + s, c), np.int64)
        xp[p:p + H, p:p + W] = x
        if d['maxmode']:
            acc = np.full((Ho, Wo, c), -129, np.int64)
            for r in range(K):
                for cc in range(K):
                    acc = np.maximum(acc, xp[r:r + s * Ho:s, cc:cc + s * Wo:s][:Ho, :Wo])
            y = acc.reshape(Ho * Wo, c).astype(np.int8)
        else:
            bias, sh, wb = _read_bias_shift(mem, d['W_base'], c)
            ng = ngroups(c)
            w = np.frombuffer(mem, dtype=np.int8, count=ng * K * K * BEAT, offset=wb).reshape(ng, K, K, 16)
            w = w.transpose(0, 3, 1, 2).reshape(ng * 16, K, K)[:c].astype(np.int64)
            acc = np.zeros((Ho, Wo, c), np.int64)
            for r in range(K):
                for cc in range(K):
                    acc += xp[r:r + s * Ho:s, cc:cc + s * Wo:s][:Ho, :Wo] * w[None, None, :, r, cc]
            y = requant(acc.reshape(Ho * Wo, c) + bias[None, :], sh[None, :], d['relu'], d['leaky'])
        _write_out(mem, d['O_base'], d['O_lg'], d['O_off'], d['O_step'], y)
    elif op == OP_EW:
        c = d['Cin']
        Ho, Wo = d['outH'], d['outW']
        if d['up']:
            Hi, Wi = d['inH'], d['inW']
            a = _view_in(mem, d['A_base'], d['A_lg'], d['A_off'], Hi * Wi, c).reshape(Hi, Wi, c)
            yy = np.arange(Ho) >> 1
            xx = np.arange(Wo) >> 1
            a = a[yy][:, xx].reshape(Ho * Wo, c)
        else:
            a = _view_in(mem, d['A_base'], d['A_lg'], d['A_off'], Ho * Wo, c)
        v = np.left_shift(a, d['shA'])
        if d['hasB']:
            b = _view_in(mem, d['B_base'], d['B_lg'], d['B_off'], Ho * Wo, c)
            v = v + np.left_shift(b, d['shB'])
        y = requant(v, d['shO'], d['relu'], d['leaky'])
        _write_out(mem, d['O_base'], d['O_lg'], d['O_off'], d['O_step'], y)
    else:
        raise ValueError('op khong hop le %d' % op)


def run_program(mem, desc_addr, n_desc):
    """Chay toan bo danh sach descriptor bang phan mem."""
    for i in range(n_desc):
        d = unpack_desc(mem[desc_addr + i * DESC_BYTES: desc_addr + (i + 1) * DESC_BYTES])
        exec_desc(mem, d)


# tien xu ly: anh BGR 640x480 -> im2col 3x3, buoc 2
# chuan hoa NanoDet (B, G, R)
NORM_MEAN = (103.53, 116.28, 123.675)
NORM_STD = (57.375, 57.12, 58.395)
# gia tri dem bien (q = x - 128)
PAD_Q = tuple(int(round(m)) - 128 for m in NORM_MEAN) + (0,)
IM2COL_C = 36          # 3x3 vi tri x 4 kenh (B, G, R, 0)


class Im2Col:
    """Dau vao lop dau (3x3, buoc 2): anh H/2 x W/2, 36 kenh int8."""

    def __init__(self, W, H, pstride=64):
        self.W, self.H = W, H
        b = [v & 0xFF for v in PAD_Q]
        pad_word = b[0] | (b[1] << 8) | (b[2] << 16) | (b[3] << 24)
        self.pad32 = np.full((H + 2, W + 2), pad_word, np.uint32)
        self.words = pstride // 4
        self.scratch = np.zeros((H // 2, W // 2, self.words), np.uint32)
        try:
            import cv2
            self._cv2 = cv2
        except Exception:
            self._cv2 = None

    def fill(self, bgr, out3d):
        """bgr (H, W, 3) -> out3d (H/2, W/2, pstride)."""
        H, W = self.H, self.W
        inner = self.pad32[1:H + 1, 1:W + 1]
        if self._cv2 is not None:
            bgra = self._cv2.cvtColor(bgr, self._cv2.COLOR_BGR2BGRA)          # A = 255
            np.bitwise_xor(bgra.view(np.uint32)[:, :, 0], np.uint32(0xFF808080), out=inner)
        else:
            v = bgr.astype(np.uint32)
            np.bitwise_xor(v[:, :, 0] | (v[:, :, 1] << 8) | (v[:, :, 2] << 16), np.uint32(0x808080), out=inner)
        Ho, Wo = H // 2, W // 2
        sc = self.scratch
        for m in range(3):
            for n in range(3):
                sc[:, :, 3 * m + n] = self.pad32[m:m + 2 * Ho:2, n:n + 2 * Wo:2]
        out32 = out3d.view(np.uint32)
        if out32.shape[2] == self.words and out3d.flags['C_CONTIGUOUS']:
            np.copyto(out32, sc)
        else:
            out32[:, :, :9] = sc[:, :, :9]


# hau xu ly: giai ma dau ra NanoDet-Plus + NMS
REG_MAX = 7


def _softmax(x, axis):
    x = x - x.max(axis=axis, keepdims=True)
    e = np.exp(x)
    return e / e.sum(axis=axis, keepdims=True)


def decode_level(q, exp, num_classes, stride, Hf, Wf, score_thr):
    """Giai ma 1 muc dau ra -> (boxes, scores, classes)."""
    scale = 2.0 ** np.asarray(exp, np.float32)          # so mu chung hoac theo tung kenh
    if scale.ndim:
        scale = scale[:num_classes + 32]
        qmax = (q[:, :num_classes].astype(np.float32) * scale[:num_classes]).max(axis=1)
    else:
        qmax = q[:, :num_classes].max(axis=1).astype(np.float32) * scale
    logit_thr = np.log(score_thr / (1.0 - score_thr))
    keep = np.nonzero(qmax >= logit_thr - 1e-6)[0]
    if keep.size == 0:
        return np.zeros((0, 4), np.float32), np.zeros(0, np.float32), np.zeros(0, np.int32)
    x = q[keep, :num_classes + 32].astype(np.float32) * scale
    cls = 1.0 / (1.0 + np.exp(-x[:, :num_classes]))
    score = cls.max(axis=1)
    reg = x[:, num_classes:num_classes + 32].reshape(-1, 4, REG_MAX + 1)
    dist = (_softmax(reg, 2) * np.arange(REG_MAX + 1, dtype=np.float32)).sum(2) * stride
    cy = (keep // Wf).astype(np.float32) * stride
    cx = (keep % Wf).astype(np.float32) * stride
    boxes = np.stack([cx - dist[:, 0], cy - dist[:, 1], cx + dist[:, 2], cy + dist[:, 3]], 1)
    ok = score >= score_thr
    return boxes[ok], score[ok], cls.argmax(1).astype(np.int32)[ok]


def head_view(mem8, h):
    """Mang int8 (H*W, 2^lg) cua 1 dau ra trong arena."""
    st = 1 << h['lg']
    return mem8[h['off']:h['off'] + h['H'] * h['W'] * st].reshape(h['H'] * h['W'], st)


def detect(meta, mem8, score_thr=0.35, iou_thr=0.6, max_det=100):
    """Giai ma 4 muc dau ra -> (boxes, scores, classes)."""
    nc = meta['num_classes']
    W, H = meta['image_W'], meta['image_H']
    bl, sl, cl = [], [], []
    for h in meta['heads']:
        q = np.array(head_view(mem8, h))[:, :nc + 32]     # chep lien tuc 1 lan (bo dem DDR khong qua cache)
        b, s, c = decode_level(q, h.get('exp_ch', h['exp']), nc, h['stride'], h['H'], h['W'], score_thr)
        bl.append(b)
        sl.append(s)
        cl.append(c)
    boxes = np.concatenate(bl, 0)
    scores = np.concatenate(sl, 0)
    classes = np.concatenate(cl, 0)
    if boxes.shape[0] == 0:
        return boxes, scores, classes
    boxes[:, 0::2] = np.clip(boxes[:, 0::2], 0, W)
    boxes[:, 1::2] = np.clip(boxes[:, 1::2], 0, H)
    k = nms(boxes, scores, classes, iou_thr, max_det)
    return boxes[k], scores[k], classes[k]


def iou_one_to_many(b, bs):
    xx1 = np.maximum(b[0], bs[:, 0])
    yy1 = np.maximum(b[1], bs[:, 1])
    xx2 = np.minimum(b[2], bs[:, 2])
    yy2 = np.minimum(b[3], bs[:, 3])
    inter = np.clip(xx2 - xx1, 0, None) * np.clip(yy2 - yy1, 0, None)
    a = (b[2] - b[0]) * (b[3] - b[1])
    a2 = (bs[:, 2] - bs[:, 0]) * (bs[:, 3] - bs[:, 1])
    return inter / np.maximum(a + a2 - inter, 1e-6)


def nms(boxes, scores, classes, iou_thr=0.6, max_det=100):
    """NMS theo tung lop."""
    order = np.argsort(-scores)
    keep = []
    while order.size > 0 and len(keep) < max_det:
        i = order[0]
        keep.append(i)
        rest = order[1:]
        if rest.size == 0:
            break
        same = classes[rest] == classes[i]
        ious = iou_one_to_many(boxes[i], boxes[rest])
        order = rest[~(same & (ious > iou_thr))]
    return np.array(keep, dtype=np.int64)


def boxes_to_cells(boxes, W=640, H=480, cell=4):
    """Hop pixel -> o 4x4."""
    gw, gh = W // cell, H // cell
    x1 = np.clip(np.floor(boxes[:, 0] / cell), 0, gw - 1)
    y1 = np.clip(np.floor(boxes[:, 1] / cell), 0, gh - 1)
    x2 = np.clip(np.ceil(boxes[:, 2] / cell) - 1, 0, gw - 1)
    y2 = np.clip(np.ceil(boxes[:, 3] / cell) - 1, 0, gh - 1)
    x2 = np.maximum(x2, x1)
    y2 = np.maximum(y2, y1)
    return np.stack([x1, y1, x2, y2], 1).astype(np.int32)


# nap model (meta.json + desc.bin + weights.bin)
def load_model_files(meta_path, desc_path, weights_path):
    with open(meta_path, 'r') as f:
        meta = json.load(f)
    with open(desc_path, 'rb') as f:
        desc = f.read()
    with open(weights_path, 'rb') as f:
        wts = f.read()
    assert len(desc) == meta['n_desc'] * DESC_BYTES, 'desc.bin khong khop meta.json'
    assert len(wts) == meta['weights_size'], 'weights.bin khong khop meta.json'
    return meta, desc, wts


def build_arena(meta, desc, wts, base_phys=0, arena=None):
    """Arena = trong so + descriptor da doi dia chi."""
    if arena is None:
        arena = bytearray(meta['arena_size'])
    mv = memoryview(arena)
    mv[meta['weights_off']:meta['weights_off'] + len(wts)] = wts
    rel = relocate_descs(desc, base_phys)
    mv[meta['desc_off']:meta['desc_off'] + len(rel)] = rel
    return arena


# ma nhan canh bao va ten hien thi
# ma nhan 7 bit: 1 = uu tien cao nhat ... 126, 127 = UNIDENTIFIED
UNK_CODE = 127
UNK_TEXT = 'UNIDENTIFIED'
MAX_NAMED = 126
DISPLAY_ALIAS = {'person': 'HUMAN', 'people': 'HUMAN', 'human': 'HUMAN', 'mask': 'MEDICAL MASK',
                 'medical_mask': 'MEDICAL MASK', 'face_mask': 'MEDICAL MASK'}


def display_name(cls):
    n = cls.strip().lower()
    return DISPLAY_ALIAS.get(n, n.replace('_', ' ').replace('-', ' ').upper())


def _rank(cls):
    n = cls.strip().lower()
    if n in ('person', 'people', 'human'):
        return 0
    if 'mask' in n:
        return 1
    return 2


def label_table(class_names, priority=None, display=None):
    """Tra ve (ma_nhan[lop], ten_hien_thi[lop]) theo thu tu uu tien."""
    names = list(class_names)
    assert len(names) <= MAX_NAMED, 'toi da %d lop co ten' % MAX_NAMED
    low = [n.strip().lower() for n in names]
    order = []
    for p in (priority or []):
        p = p.strip().lower()
        if p in low and low.index(p) not in order:
            order.append(low.index(p))
    rest = [i for i in range(len(names)) if i not in order]
    if not priority:
        rest.sort(key=lambda i: (_rank(names[i]), i))
    order += rest
    codes = [0] * len(names)
    for pos, i in enumerate(order):
        codes[i] = pos + 1
    disp_over = {k.strip().lower(): v for k, v in (display or {}).items()}
    texts = [disp_over.get(n.strip().lower(), display_name(n)) for n in names]
    return codes, texts


def label_texts(meta):
    """dict ma_nhan -> chu hien thi."""
    names = meta.get('class_names') or ['lop%d' % i for i in range(meta['num_classes'])]
    if meta.get('label_codes') and meta.get('label_names'):
        codes, texts = meta['label_codes'], meta['label_names']
    else:
        codes, texts = label_table(names)
    d = {int(c): t for c, t in zip(codes, texts)}
    d[int(meta.get('unk_code', UNK_CODE))] = UNK_TEXT
    return d
