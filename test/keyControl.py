import smbus2
from pynput import keyboard
import time

# --- I2C設定 ---
# JetsonのI2Cバス番号。使用するピンによって変更してください。
I2C_BUS = 1

# I2Cスレーブデバイスのアドレス
DEVICE_ADDRESS = 0x40

# smbus2オブジェクトの作成
try:
    bus = smbus2.SMBus(I2C_BUS)
    bus.write_byte_data(DEVICE_ADDRESS, 0xFE, 0x6A)
    bus.write_byte_data(DEVICE_ADDRESS, 0x08, 0x40)
    bus.write_byte_data(DEVICE_ADDRESS, 0x09, 0x01)
    bus.write_byte_data(DEVICE_ADDRESS, 0x0C, 0x62)
    bus.write_byte_data(DEVICE_ADDRESS, 0x0D, 0x01)
    bus.write_byte_data(DEVICE_ADDRESS, 0x00, 0x01)
    print(f"I2Cバス {I2C_BUS} に接続しました。")
except FileNotFoundError:
    print(f"エラー: I2Cバス {I2C_BUS} が見つかりません。I2Cが有効になっているか確認してください。")
    exit()

# --- キーボードイベントハンドラー ---
def on_press(key):
    """キーが押されたときの処理"""
    try:
        # キーによって異なるデータを定義
        if key.char == 'w':
            print("Wキーが押されました。データをI2Cで送信します...")
            bus.write_byte_data(DEVICE_ADDRESS, 0x0C, 0x58)
        elif key.char == 's':
            print("Sキーが押されました。データをI2Cで送信します...")
            bus.write_byte_data(DEVICE_ADDRESS, 0x0C, 0x80)
        elif key.char == 'a':
            print("Aキーが押されました。データをI2Cで送信します...")
            bus.write_byte_data(DEVICE_ADDRESS, 0x08, 0x10)
        elif key.char == 'd':
            print("Dキーが押されました。データをI2Cで送信します...")
            bus.write_byte_data(DEVICE_ADDRESS, 0x08, 0x70)
        elif key.char == 'i':
            print("Iキーが押されました。データをI2Cで送信します...")
            bus.write_byte_data(DEVICE_ADDRESS, 0x00, 0x11)
            bus.write_byte_data(DEVICE_ADDRESS, 0xFE, 0x6A)
            bus.write_byte_data(DEVICE_ADDRESS, 0x08, 0x40)
            bus.write_byte_data(DEVICE_ADDRESS, 0x09, 0x01)
            bus.write_byte_data(DEVICE_ADDRESS, 0x0C, 0x62)
            bus.write_byte_data(DEVICE_ADDRESS, 0x0D, 0x01)
            bus.write_byte_data(DEVICE_ADDRESS, 0x00, 0x81)
    except AttributeError:
        # 特殊キー（Ctrl, Altなど）は無視
        pass
    except IOError as e:
        print(f"I/Oエラーが発生しました: {e}")

def on_release(key):
    """キーが離されたときの処理"""
    try:
        # キーが離されたときに「停止」などのコマンドを送信することも可能
        if key.char in ['w', 'a', 's', 'd']:
            print(f"{key.char}キーが離されました。停止コマンドを送信します...")
            bus.write_byte_data(DEVICE_ADDRESS, 0x08, 0x40)
            bus.write_byte_data(DEVICE_ADDRESS, 0x0C, 0x62)

    except AttributeError:
        pass
    except IOError as e:
        print(f"I/Oエラーが発生しました: {e}")
        
    # Escキーでプログラムを終了
    if key == keyboard.Key.esc:
        print("Escキーが押されました。プログラムを終了します。")
        return False  # リスナーを停止する

# --- メイン処理 ---
if __name__ == "__main__":
    print("キーボードのW,A,S,Dキーを押してください。Escキーで終了します。")

    # キーボードリスナーを作成
    with keyboard.Listener(on_press=on_press, on_release=on_release) as listener:
        listener.join()
        
    # 終了時にI2Cバスを閉じる
    bus.close()
    print("I2Cバスを閉じました。")
