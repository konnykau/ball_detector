# ボール検出用のやつ
2025/12/02更新
# 使い方
①カメラをつなぐ

②環境変数の設定(``./opt/ros/jazzy/setup.bash``など)

③```ros2 run ball_detector ball_detector_node```とターミナルに打つ

④```ros2 run ball_detector ball_detector_node --debug```とするとdebugモードで起動

# git clone した後に変更すべき場所
src/main.cppの様々な部分を変えなければならない
23行目の
```"/home/crs3/camera_ws/camera_ws/fry_ws/src/ball_detector/camera_calib.yml"```
をお手元にあるcamera_calib.ymlファイルのパスに変更

75行目のボールの半径を変更

90~93行目のhsv値をdebugモードをつかって上手く設定

それに同期して180~182行目のhsv値も変更

193行目にカメラが下向き何°かを入力

194~195はゴミです。カメラは正面には向けてください。
気が向いたら実装します。

196~198行目に、自己位置制御点からのカメラのオフセット偏差を入力