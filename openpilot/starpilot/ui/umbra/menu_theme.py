"""Stratosphere dark-theme colors, rendered as opaque surfaces on the C4 OLED."""

from openpilot.starpilot.ui.raylib import rl

ICON_PURPLE = rl.Color(125, 211, 252, 255)
PRIMARY = rl.Color(56, 189, 248, 255)
SECONDARY = rl.Color(147, 165, 255, 255)
INK = rl.Color(240, 246, 255, 255)
MUTED = rl.Color(152, 176, 207, 255)
SURFACE = rl.Color(14, 26, 48, 255)
LOW = rl.Color(9, 17, 34, 255)
PRESSED = rl.Color(24, 44, 78, 255)

from functools import lru_cache
from collections import OrderedDict
from pathlib import Path


@lru_cache(maxsize=3)
def skin(name):
  tex = rl.load_texture(str(Path(__file__).with_name('skins') / (name + '.png')))
  rl.set_texture_filter(tex, rl.TextureFilter.TEXTURE_FILTER_BILINEAR)
  return tex


_card_textures = OrderedDict()


def sized_card(name, w, h):
  key = (name, w, h)
  if key not in _card_textures:
    if len(_card_textures) >= 32:
      rl.rl_draw_render_batch_active()
      _, old = _card_textures.popitem(last=False)
      rl.unload_texture(old)
    assets = Path(__file__).with_name('skins')
    sized = assets / f'{name}-{w}x{h}.png'
    if sized.is_file():
      _card_textures[key] = rl.load_texture(str(sized))
    else:
      source = rl.load_image(str(assets / (name + '.png')))
      try:
        rl.image_resize(source, w, h)
        _card_textures[key] = rl.load_texture_from_image(source)
      finally:
        rl.unload_image(source)
  _card_textures.move_to_end(key)
  return _card_textures[key]


def card(rect, secondary=False, pressed=False, *, resizing=False):
  name = 'pressed' if pressed else 'cyan' if secondary else 'violet'
  shape = (round(rect.width), round(rect.height))
  if not pressed and not resizing and 0 < shape[0] <= 536 and 0 < shape[1] <= 240:
    rl.draw_texture_ex(sized_card(name, *shape), rl.Vector2(round(rect.x), round(rect.y)), 0, 1, rl.WHITE)
    return
  tex = skin(name)
  rl.draw_texture_pro(tex, rl.Rectangle(0, 0, tex.width, tex.height), rect, rl.Vector2(0, 0), 0, rl.WHITE)


PAGE_IDLE = rl.Color(74, 96, 128, 255)
PAGE_ACTIVE = rl.Color(186, 230, 253, 255)


def page_lines(rect, count, offset):
  if count <= 1 or rect.width <= 0:
    return
  pitch = min(23, (rect.width - 20) / count)
  width = max(1, pitch * 0.74)
  x = rect.x + (rect.width - pitch * (count - 1) - width) / 2
  y = rect.y + rect.height - 5
  for i in range(count):
    rl.draw_rectangle_rounded(rl.Rectangle(round(x + i * pitch), y, width, 2), 1, 4, PAGE_IDLE)
  pos = max(0, min(count - 1, -offset / rect.width))
  rl.draw_rectangle_rounded(rl.Rectangle(round(x + pos * pitch), y - 1, width, 4), 1, 4, PAGE_ACTIVE)


def progress_bar(track, percent, phase):
  rl.draw_rectangle_rounded(track, 1, 8, rl.Color(28, 46, 78, 255))
  width = track.width * (0.35 if percent is None else max(0, min(100, percent)) / 100)
  if width < 1:
    return
  x = track.x + ((track.width - width) * phase if percent is None else 0)
  radius = min(track.height, width) / 2
  y = track.y + track.height / 2
  left, right = round(x + radius), round(x + width - radius)
  rl.draw_circle_v(rl.Vector2(left, y), radius, SECONDARY)
  if right > left:
    rl.draw_circle_v(rl.Vector2(right, y), radius, PRIMARY)
    rl.draw_rectangle_gradient_h(left, round(y - radius), right - left, round(2 * radius), SECONDARY, PRIMARY)


def upload_image(im):
  image = rl.gen_image_color(im.width, im.height, rl.BLANK)
  try:
    image.data.cast('B')[:] = im.convert('RGBA').tobytes()
    return rl.load_texture_from_image(image)
  finally:
    rl.unload_image(image)
