"""Read only the RMUA HUD from its own XComposite pixmap, even when occluded."""
import ctypes as c
import json
from pathlib import Path
import re
import subprocess
import sys
import time

from PIL import Image


def simulator_window(tree):
    ids = re.findall(r'^\s*(0x[\da-fA-F]+) "RMUA\s*"\s*:\s*'
                     r'\("RMUA-Linux-Shipping" "RMUA-Linux-Shipping"\)\s+1280x720[+-]', tree, re.M)
    if len(ids) != 1:
        raise RuntimeError('expected one matching RMUA simulator window')
    return int(ids[0], 16)


class XImage(c.Structure):
    # Only the public XImage prefix through bits_per_pixel is accessed.
    _fields_ = [('width', c.c_int), ('height', c.c_int), ('offset', c.c_int),
                ('format', c.c_int), ('data', c.c_void_p), ('order', c.c_int),
                ('unit', c.c_int), ('bit_order', c.c_int), ('pad', c.c_int),
                ('depth', c.c_int), ('stride', c.c_int), ('bits', c.c_int)]


def bind(lib, name, result, *args):
    f = getattr(lib, name)
    f.restype, f.argtypes = result, args
    return f


def capture(run):
    x, composite = c.CDLL('libX11.so.6'), c.CDLL('libXcomposite.so.1')
    display, xid, integer = c.c_void_p, c.c_ulong, c.c_int
    redirect = bind(composite, 'XCompositeRedirectWindow', None, display, xid, integer)
    pixmap = bind(composite, 'XCompositeNameWindowPixmap', xid, display, xid)
    get = bind(x, 'XGetImage', c.POINTER(XImage), display, xid, integer, integer,
               c.c_uint, c.c_uint, xid, integer)
    free = bind(x, 'XFreePixmap', integer, display, xid)
    destroy = bind(x, 'XDestroyImage', integer, c.POINTER(XImage))
    close = bind(x, 'XCloseDisplay', integer, display)
    tree = subprocess.check_output(['xwininfo', '-root', '-tree'], timeout=3)
    window = simulator_window(tree.decode(errors='replace'))
    out = run/'hud'
    out.mkdir()
    connection = bind(x, 'XOpenDisplay', display, c.c_char_p)(None)
    if not connection:
        raise RuntimeError('no X display')
    try:
        redirect(connection, window, 0)  # CompositeRedirectAutomatic
        bind(x, 'XSync', integer, display, integer)(connection, 0)
        time.sleep(.25)
        with (out/'frames.jsonl').open('x', buffering=1) as log:
            index = 0
            while not (run/'hud_stop').exists():
                drawable = pixmap(connection, window)
                start = time.monotonic()
                try:
                    img = get(connection, drawable, 1025, 0, 255, 320, 0xffffffff, 2)
                    if not img:
                        raise RuntimeError('HUD pixmap unavailable')
                    try:
                        h = img.contents
                        if (h.width, h.height, h.bits, h.order) != (255, 320, 32, 0) or not 1020 <= h.stride <= 4096:
                            raise RuntimeError('unexpected XImage format')
                        data = c.string_at(h.data, h.stride*320)
                        frame = Image.frombytes('RGB', (255,320), data, 'raw', 'BGRX', h.stride, 1)
                    finally:
                        destroy(img)
                finally:
                    free(connection, drawable)
                name = 'hud_%04d.png' % index
                frame.save(out/name)
                print(json.dumps(dict(file=name, monotonic=start, window=window)), file=log)
                index += 1
                time.sleep(1.)
    finally:
        close(connection)


if __name__ == '__main__':
    capture(Path(sys.argv[1]))
