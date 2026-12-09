# 원본 로버(RG2-FT)와 SuperDOGE 로버(넓은 집게)를 나란히 놓는다.
import sys
from PIL import Image, ImageDraw, ImageFont
a, b, out = sys.argv[1:4]
H = 660
def fit(p):
    im = Image.open(p).convert("RGB")
    w = round(im.width * H / im.height)
    return im.resize((w, H), Image.LANCZOS)
A, B = fit(a), fit(b)
# 정사각형 초상화는 가운데를 원본과 같은 비율로 맞춘다
bar, gap = 56, 16
W = A.width + B.width + gap
canvas = Image.new("RGB", (W, H + bar), "white")
canvas.paste(A, (0, 0)); canvas.paste(B, (A.width + gap, 0))
d = ImageDraw.Draw(canvas)
font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 24)
for x, w, t in ((0, A.width, "Original: OnRobot RG2-FT gripper"), (A.width + gap, B.width, "SuperDOGE: wide parallel gripper")):
    d.rectangle([x, H, x + w, H + bar], fill="#1f2430")
    tw = d.textlength(t, font=font)
    d.text((x + (w - tw) / 2, H + 13), t, fill="white", font=font)
canvas.save(out)
print(canvas.size)
