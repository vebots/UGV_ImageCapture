import os
import json
import time
from datetime import datetime
import numpy as np
import cv2 as cv



# --------- 設定 ---------
CHESSBOARD_SIZE = (9, 6)          # 内点（列, 行）
SQUARE_SIZE_MM = 23.0             # マス一辺 [mm]
MIN_SAMPLES_PER_CAMERA = 20       # 目標枚数（15〜25推奨）
AUTO_CAPTURE = True               # True: コーナ検出で自動保存
AUTO_INTERVAL_SEC = 0.7           # 自動保存の最小間隔
DISPLAY_SCALE = 0.7               # 表示縮小（高解像度表示負荷対策）
COLOR_SIZE = (1920, 1080)         # 取得解像度（環境に応じて調整）
FPS = 30

OUTPUT_DIR = "./calib_out"
os.makedirs(OUTPUT_DIR, exist_ok=True)

# --------- 3D object points（平面）---------
objp = np.zeros((CHESSBOARD_SIZE[0] * CHESSBOARD_SIZE[1], 3), np.float32)
objp[:, :2] = np.mgrid[0:CHESSBOARD_SIZE[0], 0:CHESSBOARD_SIZE[1]].T.reshape(-1, 2)
objp *= SQUARE_SIZE_MM

# --------- Orbbec SDK 準備 ---------
try:
    import ob
    print(ob.__file__)
except ImportError:
    raise RuntimeError(
        "orbbecpy (import ob) が見つかりません。Orbbec SDK の Python バインディングをインストールしてください。"
    )


def list_devices():
    ctx = ob.Context()
    dev_list = ctx.query_devices()
    devs = []
    for i in range(dev_list.get_count()):
        d = dev_list.get_device(i)
        info = d.get_device_info()
        devs.append({
            "index": i,
            "device": d,
            "name": info.name(),
            "sn": info.serial_number()
        })
    return devs

def start_color_stream(device, width, height, fps):
    pipe = ob.Pipeline(device)
    cfg = ob.Config()
    # カラーストリーム（RGB）を有効化
    cfg.enable_stream(
        ob.SensorType.COLOR, width, height, ob.Format.RGB, fps
    )
    pipe.start(cfg)
    return pipe

def fetch_color_frame(pipe, timeout_ms=1000):
    frames = pipe.wait_for_frames(timeout_ms)
    color = frames.get_color_frame()
    if color is None:
        return None
    w, h = color.get_width(), color.get_height()
    data = np.frombuffer(color.get_data(), dtype=np.uint8)
    img = data.reshape((h, w, 3))
    # OpenCVはBGR想定なのでRGB→BGRに変換
    img = cv.cvtColor(img, cv.COLOR_RGB2BGR)
    return img

def ensure_dir(path):
    os.makedirs(path, exist_ok=True)

def draw_status(img, text, y=30):
    cv.putText(img, text, (20, y), cv.FONT_HERSHEY_SIMPLEX, 0.7, (0,255,0), 2, cv.LINE_AA)

def save_intrinsics(sn, K, D, image_size, reproj_err):
    # JSON
    payload = {
        "SN": sn,
        "image_size": {"width": image_size[0], "height": image_size[1]},
        "chessboard": {"cols": CHESSBOARD_SIZE[0], "rows": CHESSBOARD_SIZE[1], "square_size_mm": SQUARE_SIZE_MM},
        "K": K.tolist(),
        "D": D.tolist(),
        "mean_reprojection_error_px": float(reproj_err)
    }
    with open(os.path.join(OUTPUT_DIR, f"{sn}_intrinsics.json"), "w") as f:
        json.dump(payload, f, indent=2)

    # OpenCV YAML（FileStorage）
    fs = cv.FileStorage(os.path.join(OUTPUT_DIR, f"{sn}_intrinsics.yml"), cv.FILE_STORAGE_WRITE)
    fs.write("SN", sn)
    fs.write("image_width", int(image_size[0]))
    fs.write("image_height", int(image_size[1]))
    fs.write("chessboard_cols", int(CHESSBOARD_SIZE[0]))
    fs.write("chessboard_rows", int(CHESSBOARD_SIZE[1]))
    fs.write("square_size_mm", float(SQUARE_SIZE_MM))
    fs.write("camera_matrix", K)
    fs.write("dist_coeffs", D)
    fs.write("mean_reprojection_error_px", float(reproj_err))
    fs.release()

def calibrate_one_camera(sn, image_list):
    objpoints, imgpoints = [], []
    gray_size = None

    for fname in image_list:
        img = cv.imread(fname)
        if img is None:
            continue
        gray = cv.cvtColor(img, cv.COLOR_BGR2GRAY)
        ret, corners = cv.findChessboardCorners(gray, CHESSBOARD_SIZE, None)
        if not ret:
            continue
        corners2 = cv.cornerSubPix(gray, corners, (11,11), (-1,-1),
                                   (cv.TERM_CRITERIA_EPS + cv.TERM_CRITERIA_MAX_ITER, 30, 1e-3))
        objpoints.append(objp)
        imgpoints.append(corners2)
        gray_size = gray.shape[::-1]

    if len(objpoints) < 10:
        raise RuntimeError(f"{sn}: 有効なコーナ検出が少なすぎます（{len(objpoints)} < 10）。姿勢を変えて撮り直してください。")

    # キャリブレーション
    ret, K, D, rvecs, tvecs = cv.calibrateCamera(objpoints, imgpoints, gray_size, None, None)

    # 再投影誤差（平均）
    mean_err = 0.0
    for i in range(len(objpoints)):
        proj, _ = cv.projectPoints(objpoints[i], rvecs[i], tvecs[i], K, D)
        err = cv.norm(imgpoints[i], proj, cv.NORM_L2) / len(proj)
        mean_err += err
    mean_err /= len(objpoints)

    save_intrinsics(sn, K, D, gray_size, mean_err)
    print(f"[OK] {sn}: Calibration done. mean reprojection error = {mean_err:.4f} px")
    return K, D, mean_err

def capture_and_calibrate_for_device(dev_entry):
    sn = dev_entry["sn"]
    name = dev_entry["name"]
    print(f"\n===== Device: {name}  SN: {sn} =====")

    # 出力先（画像保存）
    cam_dir = os.path.join(OUTPUT_DIR, sn)
    ensure_dir(cam_dir)

    pipe = start_color_stream(dev_entry["device"], COLOR_SIZE[0], COLOR_SIZE[1], FPS)
    print("Color stream started. Move the chessboard to various poses.")
    print("Keys: [a] toggle auto-capture, [s] save manually, [c] calibrate when enough, [q] next camera")

    saved = 0
    auto = AUTO_CAPTURE
    last_save_time = 0.0

    try:
        while True:
            img = fetch_color_frame(pipe, timeout_ms=2000)
            if img is None:
                print("No frame. Retrying...")
                continue

            # チェスボード検出
            gray = cv.cvtColor(img, cv.COLOR_BGR2GRAY)
            ret, corners = cv.findChessboardCorners(gray, CHESSBOARD_SIZE, None)
            disp = cv.resize(img, (int(img.shape[1]*DISPLAY_SCALE), int(img.shape[0]*DISPLAY_SCALE)))

            if ret:
                corners2 = cv.cornerSubPix(gray, corners, (11,11), (-1,-1),
                                           (cv.TERM_CRITERIA_EPS + cv.TERM_CRITERIA_MAX_ITER, 30, 1e-3))
                cv.drawChessboardCorners(img, CHESSBOARD_SIZE, corners2, ret)
                disp = cv.resize(img, (disp.shape[1], disp.shape[0]))
                now = time.time()
                if auto and (now - last_save_time) > AUTO_INTERVAL_SEC and saved < MIN_SAMPLES_PER_CAMERA:
                    # 自動保存
                    ts = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
                    out = os.path.join(cam_dir, f"{sn}_{ts}.png")
                    cv.imwrite(out, img)
                    saved += 1
                    last_save_time = now

            draw_status(disp, f"SN: {sn}  Saved: {saved}/{MIN_SAMPLES_PER_CAMERA}")
            draw_status(disp, f"AutoCapture: {'ON' if auto else 'OFF'} (a: toggle)", y=60)
            draw_status(disp, "[s]save  [c]calibrate  [q]next", y=90)
            cv.imshow("Calib", disp)
            key = cv.waitKey(1) & 0xFF

            if key == ord('a'):
                auto = not auto
            elif key == ord('s') and ret:
                ts = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
                out = os.path.join(cam_dir, f"{sn}_{ts}.png")
                cv.imwrite(out, img)
                saved += 1
                last_save_time = time.time()
            elif key == ord('c'):
                # 十分撮れたと見なして校正
                break
            elif key == ord('q'):
                # 次のカメラへ（撮影が少ないと後で失敗する可能性）
                break

            # 自動で十分集まったら校正へ
            if saved >= MIN_SAMPLES_PER_CAMERA:
                break

    finally:
        pipe.stop()
        cv.destroyAllWindows()

    # 画像一覧を取得して校正
    image_list = sorted([os.path.join(cam_dir, f) for f in os.listdir(cam_dir) if f.lower().endswith(".png")])
    if len(image_list) < 10:
        print(f"[WARN] {sn}: 有効画像が少ない可能性があります（{len(image_list)}枚）。")
    calibrate_one_camera(sn, image_list)


def main():
    devices = list_devices()
    if not devices:
        print("No Orbbec devices found.")
        return

    print("Detected devices:")
    for i, d in enumerate(devices):
        print(f"  [{i}] {d['name']}  SN={d['sn']}")

    # 1台ずつ順に処理
    for d in devices:
        capture_and_calibrate_for_device(d)

    print("\nAll cameras finished. Intrinsics saved in:", os.path.abspath(OUTPUT_DIR))

if __name__ == "__main__":
    main()
