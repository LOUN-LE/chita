"""신호등 원본(HEIC 사진 + MOV 영상) → 라벨링용 JPG 변환.

아이폰 HEIC 사진과 MOV 영상을 labelImg 가 읽을 수 있는 JPG 로 바꿔
label_work/images/ 에 모은다. 라벨링은 이 JPG 들에 대해 진행한다.

사용 예:
    python convert_heic.py --src "%USERPROFILE%/Desktop/신호등" --out label_work/images
    python convert_heic.py --src "..." --out label_work/images --every 10   # 영상 프레임 간격
"""

import argparse
import os

from PIL import Image
import pillow_heif

pillow_heif.register_heif_opener()

IMG_EXT = ('.heic', '.heif', '.jpg', '.jpeg', '.png')
VID_EXT = ('.mov', '.mp4', '.avi', '.mkv')


def convert_image(path, out_dir):
    stem = os.path.splitext(os.path.basename(path))[0]
    out_path = os.path.join(out_dir, stem + '.jpg')
    if os.path.exists(out_path):
        return 0
    try:
        img = Image.open(path).convert('RGB')
        img.save(out_path, 'JPEG', quality=92)
        return 1
    except Exception as e:
        print(f"  [실패] {path}: {e}")
        return 0


def extract_video(path, out_dir, every):
    import cv2
    stem = os.path.splitext(os.path.basename(path))[0]
    cap = cv2.VideoCapture(path)
    if not cap.isOpened():
        print(f"  [건너뜀] 열 수 없음: {path}")
        return 0
    idx, saved = 0, 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        if idx % every == 0:
            out_path = os.path.join(out_dir, f"{stem}_{idx:06d}.jpg")
            if not os.path.exists(out_path):
                cv2.imwrite(out_path, frame)
                saved += 1
        idx += 1
    cap.release()
    return saved


def main():
    parser = argparse.ArgumentParser(description='신호등 원본 → 라벨링용 JPG')
    parser.add_argument('--src', required=True, help='원본 폴더 (신호등)')
    parser.add_argument('--out', default='label_work/images', help='출력 폴더')
    parser.add_argument('--every', type=int, default=10,
                        help='영상 N프레임마다 1장 (기본: 10)')
    parser.add_argument('--no-video', action='store_true', help='영상은 건너뛰기')
    args = parser.parse_args()

    os.makedirs(args.out, exist_ok=True)
    n_img, n_vid = 0, 0
    files = sorted(os.listdir(args.src))
    for name in files:
        path = os.path.join(args.src, name)
        low = name.lower()
        if low.endswith(IMG_EXT):
            n_img += convert_image(path, args.out)
        elif low.endswith(VID_EXT) and not args.no_video:
            got = extract_video(path, args.out, args.every)
            print(f"  영상 {name}: {got}장 추출")
            n_vid += got

    print(f"\n완료 → {args.out}/")
    print(f"  사진 {n_img}장 + 영상프레임 {n_vid}장 = 총 {n_img + n_vid}장")


if __name__ == '__main__':
    main()
