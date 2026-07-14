"""라벨링/학습용 이미지 리사이즈 (긴 변 기준 축소).

원본 해상도가 너무 커서(아이폰 4032px) git/학습에 과함.
긴 변을 max_side 로 줄이고 재저장한다. YOLO 라벨은 정규화 좌표라 영향 없음.
"""

import argparse
import os

from PIL import Image


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dir', default='images')
    ap.add_argument('--max-side', type=int, default=1920)
    ap.add_argument('--quality', type=int, default=87)
    args = ap.parse_args()

    files = [f for f in os.listdir(args.dir) if f.lower().endswith('.jpg')]
    done = 0
    for name in files:
        path = os.path.join(args.dir, name)
        img = Image.open(path)
        w, h = img.size
        long_side = max(w, h)
        if long_side <= args.max_side:
            continue
        scale = args.max_side / long_side
        new = img.resize((round(w * scale), round(h * scale)), Image.LANCZOS)
        new.save(path, 'JPEG', quality=args.quality)
        done += 1
    print(f"리사이즈 완료: {done}/{len(files)} 장 (긴 변 {args.max_side}px)")


if __name__ == '__main__':
    main()
