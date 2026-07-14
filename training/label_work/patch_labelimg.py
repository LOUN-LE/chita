"""labelImg 1.8.6 + 최신 PyQt5 의 float/int 크래시 패치.

최신 PyQt5(sip)는 setValue 등에 float 를 넣으면 TypeError 로 죽는다.
labelImg.py / canvas.py 의 알려진 문제 지점을 int() 로 감싸 수정한다.
(원본은 .bak 로 백업)
"""

import os
import re
import shutil

import labelImg

D = os.path.dirname(labelImg.__file__)
LIBS = os.path.join(D, 'libs')


def patch(path, replacements):
    if not os.path.exists(path):
        print(f"[없음] {path}")
        return
    src = open(path, encoding='utf-8').read()
    if not os.path.exists(path + '.bak'):
        shutil.copy(path, path + '.bak')
    changed = 0
    for old, new in replacements:
        if old in src and new not in src:
            src = src.replace(old, new)
            changed += 1
    open(path, 'w', encoding='utf-8').write(src)
    print(f"[패치] {os.path.basename(path)}: {changed}곳 수정")


# labelImg.py
patch(os.path.join(D, 'labelImg.py'), [
    ("bar.setValue(bar.value() + bar.singleStep() * units)",
     "bar.setValue(int(bar.value() + bar.singleStep() * units))"),
    ("self.zoom_widget.setValue(value)",
     "self.zoom_widget.setValue(int(value))"),
    ("bar.setValue(bar.value() + bar.singleStep() * (num_pixels / (8 * 15)))",
     "bar.setValue(int(bar.value() + bar.singleStep() * (num_pixels / (8 * 15))))"),
])

# libs/canvas.py  (그리기 좌표 float -> int)
canvas = os.path.join(LIBS, 'canvas.py')
if os.path.exists(canvas):
    src = open(canvas, encoding='utf-8').read()
    if not os.path.exists(canvas + '.bak'):
        shutil.copy(canvas, canvas + '.bak')
    # 페인트 이벤트의 좌표 그리기: 정수 강제
    fixes = [
        ("p.drawLine(self.prev_point.x(), 0, self.prev_point.x(), self.pixmap.height())",
         "p.drawLine(int(self.prev_point.x()), 0, int(self.prev_point.x()), int(self.pixmap.height()))"),
        ("p.drawLine(0, self.prev_point.y(), self.pixmap.width(), self.prev_point.y())",
         "p.drawLine(0, int(self.prev_point.y()), int(self.pixmap.width()), int(self.prev_point.y()))"),
    ]
    ch = 0
    for old, new in fixes:
        if old in src and new not in src:
            src = src.replace(old, new)
            ch += 1
    open(canvas, 'w', encoding='utf-8').write(src)
    print(f"[패치] canvas.py: {ch}곳 수정")

print("완료. labelImg 를 다시 실행하세요.")
