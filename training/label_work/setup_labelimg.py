"""labelImg 를 열면 바로 라벨링만 하면 되도록 설정 파일(~/.labelImgSettings.pkl)을 미리 구성.

- 이미지 폴더: label_work/images  (마지막 연 폴더로 지정)
- 라벨 저장 폴더: label_work/labels
- 저장 포맷: YOLO (txt)  ← 매번 버튼 누를 필요 없음
- 자동 저장: 켬 (다음 사진으로 넘기면 자동 저장)
"""

import os

from libs.settings import Settings
from libs.labelFile import LabelFileFormat
from libs.constants import (
    SETTING_SAVE_DIR,
    SETTING_LAST_OPEN_DIR,
    SETTING_LABEL_FILE_FORMAT,
    SETTING_AUTO_SAVE,
    SETTING_ADVANCE_MODE,
    SETTING_SINGLE_CLASS,
)

BASE = os.path.dirname(os.path.abspath(__file__))
IMAGES = os.path.join(BASE, 'images')
LABELS = os.path.join(BASE, 'labels')

os.makedirs(LABELS, exist_ok=True)

s = Settings()
s.load()
s[SETTING_SAVE_DIR] = LABELS
s[SETTING_LAST_OPEN_DIR] = IMAGES
s[SETTING_LABEL_FILE_FORMAT] = LabelFileFormat.YOLO
s[SETTING_AUTO_SAVE] = True
s[SETTING_SINGLE_CLASS] = False
s[SETTING_ADVANCE_MODE] = False
s.save()

print("labelImg 설정 완료:")
print(f"  이미지 폴더  : {IMAGES}")
print(f"  라벨 저장    : {LABELS}")
print(f"  저장 포맷    : YOLO")
print(f"  자동 저장    : ON")
print(f"  설정파일     : {s.path}")
