# ボール検出用のやつ
2025/12/02更新
# 使い方
①カメラをつなぐ

②環境変数の設定(``./opt/ros/jazzy/setup.bash``など)

③```ros2 run ball_detector ball_detector_node --nondebug```とターミナルに打つと起動

④もしくは```ros2 launch ball_detector debug_launch.py```とするとdebugモードで起動

# git clone した後に変更すべき場所
todo
<!-- src/main.cppの様々な部分を変えなければならない
29行目の
```"/home/crs3/camera_ws/camera_ws/fry_ws/src/ball_detector/camera_calib.yml"```
をお手元にあるcamera_calib.ymlファイルのパスに変更

76行目のボールの半径を変更

91~94行目のhsv値をdebugモードをつかって上手く設定

202行目にカメラが下向き何°かを入力

203~204はゴミです。カメラは正面には向けてください。
気が向いたら実装します。

205~207行目に、自己位置制御点からのカメラのオフセット偏差を入力 -->