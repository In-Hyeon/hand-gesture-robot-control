"""통합 조작 창(control_app)용 선 아이콘. 아이콘 글꼴·파일 없이 PIL로 그린다(24칸 격자, 선 2칸, 둥근 끝).

4배로 그린 뒤 줄여서 가장자리를 부드럽게 한다. 자체 점검: python -m hand_teleop.icons out.png
"""
from PIL import Image, ImageDraw

SS = 4  # 초과 표본 배율


def _arc_arrow(d, s, w, c):
    """시계 방향으로 도는 화살표(새로고침·정지 해제): 오른쪽 위가 트인 원 + 맨 위 끝의 화살촉."""
    d.arc([5 * s, 5 * s, 19 * s, 19 * s], -40, 270, fill=c, width=w)
    pts = [(10.5, 2), (13.5, 5), (10.5, 8)]
    d.line([(x * s, y * s) for x, y in pts], fill=c, width=w, joint="curve")


def _draw(name, d, s, w, c):
    L = lambda *pts: d.line([(x * s, y * s) for x, y in pts], fill=c, width=w, joint="curve")  # noqa: E731
    dot = lambda x, y, r: d.ellipse([(x - r) * s, (y - r) * s, (x + r) * s, (y + r) * s], fill=c)  # noqa: E731
    if name == "plug":  # 플러그: 두 핀 + 몸통 + 선
        L((9, 3), (9, 7)); L((15, 3), (15, 7))
        d.rounded_rectangle([6 * s, 7 * s, 18 * s, 14 * s], radius=3 * s, outline=c, width=w)
        L((12, 14), (12, 17)); L((12, 17), (12, 21))
    elif name == "arm":  # 로봇팔: 받침 + 링크 두 개 + 관절 + 집게
        L((5, 20), (13, 20)); L((9, 20), (9, 16))
        L((9, 16), (7, 9)); L((7, 9), (16, 6)); dot(9, 16, 1.8); dot(7, 9, 1.8)
        L((16, 6), (19, 8)); L((16, 6), (18, 3))
    elif name == "power":
        d.arc([5 * s, 5 * s, 19 * s, 19 * s], -60, 240, fill=c, width=w)
        L((12, 3), (12, 11))
    elif name == "check":
        L((5, 12.5), (10, 17.5), (19, 7))
    elif name == "stop":
        d.rounded_rectangle([6 * s, 6 * s, 18 * s, 18 * s], radius=2.5 * s, fill=c)
    elif name == "play":
        d.polygon([(8 * s, 5 * s), (19 * s, 12 * s), (8 * s, 19 * s)], fill=c)
    elif name in ("refresh", "reset"):
        _arc_arrow(d, s, w, c)
    elif name == "grip":  # 집게: 마주 보는 두 턱
        L((4, 5), (10, 5), (10, 12), (8, 19)); L((20, 5), (14, 5), (14, 12), (16, 19))
    elif name == "hand":  # 손바닥 + 손가락 넷 + 엄지
        for x, top in ((8, 6), (11, 4), (14, 4.5), (17, 7)):
            L((x, top), (x, 13))
        d.rounded_rectangle([7 * s, 11 * s, 18 * s, 20 * s], radius=4 * s, outline=c, width=w)
        L((7, 15), (4.5, 11.5))
    elif name == "sliders":  # 설정: 가로 선 셋 + 손잡이
        for y, x in ((6, 15), (12, 8), (18, 13)):
            L((4, y), (x - 3.2, y)); L((x + 3.2, y), (20, y))  # 손잡이 자리는 비워 둔다(바탕색을 몰라서)
            d.ellipse([(x - 2.6) * s, (y - 2.6) * s, (x + 2.6) * s, (y + 2.6) * s], outline=c, width=w)
    elif name == "dot":  # 상태 표시등
        dot(12, 12, 5)
    elif name == "speed":  # 계기판 + 바늘
        d.arc([3 * s, 6 * s, 21 * s, 24 * s], 180, 360, fill=c, width=w)
        L((12, 15), (16.5, 9.5)); dot(12, 15, 1.6)
    else:
        raise ValueError(name)


def icon(name: str, color: str, size: int = 20) -> Image.Image:
    """투명 바탕 RGBA 아이콘 (size×size 픽셀)."""
    s = size * SS / 24
    img = Image.new("RGBA", (size * SS, size * SS), (0, 0, 0, 0))
    _draw(name, ImageDraw.Draw(img), s, max(1, round(2 * s)), color)
    return img.resize((size, size), Image.LANCZOS)


NAMES = ("plug", "arm", "power", "check", "stop", "play", "refresh", "reset", "grip", "hand", "speed", "dot", "sliders")

if __name__ == "__main__":  # 모든 아이콘을 한 줄로 그려 파일로 저장
    import sys
    sheet = Image.new("RGBA", (len(NAMES) * 56, 56), "#1C1F2B")
    for i, n in enumerate(NAMES):
        im = icon(n, "#E8EAF2", 48)
        assert im.size == (48, 48) and im.getbbox(), n
        sheet.alpha_composite(im, (i * 56 + 4, 4))
    out = sys.argv[1] if len(sys.argv) > 1 else "icons_check.png"
    sheet.save(out)
    print("icons self-check OK:", out)
