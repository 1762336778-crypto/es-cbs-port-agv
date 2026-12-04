# -*- coding: utf-8 -*-
"""mat5read.py —— 极简 MAT v5 读取器（纯 numpy，不依赖 scipy）

只支持本论文用到的类型：
  miDOUBLE(9) / miSINGLE(7) / miINT8(1) / miUINT8(2) / miINT32(5) / miUINT32(6)
  miMATRIX(14)  —— 含 cell（miMATRIX 嵌套）
  miCOMPRESSED(15) —— 不支持，会明确报错

用法：d = mat5read(path)  ->  dict[str, np.ndarray | list]
"""
import struct
import numpy as np

MI = {1: 'i1', 2: 'u1', 3: 'i2', 4: 'u2', 5: 'i4', 6: 'u4',
      7: 'f4', 9: 'f8', 12: 'i8', 13: 'u8'}

MI_INT8, MI_UINT8, MI_INT32, MI_UINT32 = 1, 2, 5, 6
MI_MATRIX, MI_COMPRESSED = 14, 15
MI_DOUBLE, MI_SINGLE = 9, 7

MX_DOUBLE, MX_SINGLE, MX_CELL, MX_CHAR, MX_LOGICAL = 6, 7, 1, 4, 9


def _read_tag(buf, pos):
    """返回 (type, nbytes, data_start, next_pos)"""
    v = struct.unpack_from('<I', buf, pos)[0]
    small = v >> 16
    if small:                      # small data element，低 16 位是字节数
        typ = v & 0xFFFF
        n = v >> 16
        return typ, n, pos + 4, pos + 8
    typ = v
    n = struct.unpack_from('<I', buf, pos + 4)[0]
    pad = (-n) % 8                 # 补齐到 8 字节
    return typ, n, pos + 8, pos + 8 + n + pad


def _read_matrix(buf, pos):
    """解析一个 miMATRIX，返回 (值, next_pos)"""
    pos0 = pos
    typ, n, d, nxt = _read_tag(buf, pos)
    end = pos0 + 8 + n + ((-n) % 8)

    # ---- array flags ----
    t1, n1, d1, _ = _read_tag(buf, d)
    flags = struct.unpack_from('<I', buf, d1)[0]
    mx_class = flags & 0xFF

    # ---- dimensions ----
    p = d1 + ((n1 + 7) // 8) * 8
    t2, n2, d2, _ = _read_tag(buf, p)
    dims = struct.unpack_from('<%di' % (n2 // 4), buf, d2)
    p = d2 + ((n2 + 7) // 8) * 8

    # ---- name ----
    t3, n3, d3, p = _read_tag(buf, p)
    # 跳过名字

    shape = tuple(dims)
    if mx_class == MX_CELL:
        items = []
        for _ in range(int(np.prod(shape))):
            v, p = _read_matrix(buf, p)
            items.append(v)
        return items, end

    # 实部数据
    t4, n4, d4, p = _read_tag(buf, p)
    if t4 in (MI_DOUBLE, MI_SINGLE):
        dt = MI[t4]
        arr = np.frombuffer(buf, dtype=np.dtype('<' + dt), count=n4 // np.dtype(dt).itemsize,
                            offset=d4).copy()
    elif t4 in MI:
        dt = MI[t4]
        arr = np.frombuffer(buf, dtype=np.dtype('<' + dt), count=n4 // np.dtype(dt).itemsize,
                            offset=d4).copy()
    else:
        arr = np.array([])

    if mx_class == MX_CHAR:
        s = arr.tobytes().decode('utf-8', 'ignore').strip()
        return s, end

    arr = arr.reshape(shape, order='F')
    if mx_class == MX_LOGICAL:
        arr = arr.astype(bool)
    return arr, end


def mat5read(path):
    buf = open(path, 'rb').read()
    if len(buf) < 128:
        raise ValueError('too short')
    ver = struct.unpack_from('<H', buf, 124)[0]
    if ver == 0x0200:
        raise ValueError('MATLAB v7.3 (HDF5) 不支持，请用 v7 保存')
    pos = 128
    out = {}
    while pos + 8 <= len(buf):
        typ, n, d, nxt = _read_tag(buf, pos)
        if typ == MI_COMPRESSED:
            import zlib
            raw = zlib.decompress(buf[d:d + n])
            out.update(dict(_walk(raw)))
            pos = d + n          # 压缩元素不做 8 字节补齐（实测）
            continue
        if typ != MI_MATRIX:
            pos = nxt
            continue
        # 名字要先读出来
        v, nxt2 = _read_matrix(buf, pos)
        # 重新取一次名字
        t1, n1, d1, _ = _read_tag(buf, d)
        p = d1 + ((n1 + 7) // 8) * 8
        t2, n2, d2, _ = _read_tag(buf, p)
        p = d2 + ((n2 + 7) // 8) * 8
        t3, n3, d3, _ = _read_tag(buf, p)
        name = buf[d3:d3 + n3].decode('utf-8', 'ignore').strip()
        out[name] = v
        pos = nxt2
    return out


def _walk(buf):
    pos = 0
    while pos + 8 <= len(buf):
        typ, n, d, nxt = _read_tag(buf, pos)
        if typ != MI_MATRIX:
            pos = nxt
            continue
        v, nxt2 = _read_matrix(buf, pos)
        t1, n1, d1, _ = _read_tag(buf, d)
        pp = d1 + ((n1 + 7) // 8) * 8
        t2, n2, d2, _ = _read_tag(buf, pp)
        pp = d2 + ((n2 + 7) // 8) * 8
        t3, n3, d3, _ = _read_tag(buf, pp)
        name = buf[d3:d3 + n3].decode('utf-8', 'ignore').strip()
        yield name, v
        pos = nxt2
