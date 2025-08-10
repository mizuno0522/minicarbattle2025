import cv2

# ウィンドウの固定サイズを設定
WINDOW_WIDTH = 640
WINDOW_HEIGHT = 480

# USBカメラのデバイス番号を指定
camera_device = 0

# カメラをオープン
cap = cv2.VideoCapture(camera_device)

# カメラが正しくオープンできたか確認
if not cap.isOpened():
    print("カメラを開けませんでした。デバイス番号を確認してください。")
    exit()

# ウィンドウを作成し、サイズを調整可能に設定
# `cv2.WINDOW_NORMAL` を使用することで、ユーザーが手動でサイズを変更できます
cv2.namedWindow('USB Camera', cv2.WINDOW_NORMAL)

# ウィンドウの初期サイズを設定
cv2.resizeWindow('USB Camera', WINDOW_WIDTH, WINDOW_HEIGHT)

while True:
    # フレームをキャプチャ
    ret, frame = cap.read()

    # フレームが読み込めなかった場合はループを抜ける
    if not ret:
        print("フレームを読み込めませんでした。")
        break

    # 取得したフレームをウィンドウに表示
    cv2.imshow('USB Camera', frame)

    # 'q'キーが押されたらループを抜ける
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

# キャプチャを解放し、すべてのウィンドウを閉じる
cap.release()
cv2.destroyAllWindows()
