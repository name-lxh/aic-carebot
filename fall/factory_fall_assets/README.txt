厂家跌倒检测接入版
房间巡视、语音问答后，以厂家YOLOv5模型识别fall/no fall，阈值0.5，连续2秒确认。
相机使用现有/camera/rgb/image_raw，不启动第二个相机。
确认后保留疑似跌倒询问、模拟120播报及原有安全返回检查。
不修改厂家文件，不写共享fall.txt，不重复播放厂家fall.mp3，不拨打电话。
依赖工控机原有~/yolov5-mask-42-master与~/anaconda3/envs/yolo；模型已复制进队目录。
完整启动：bash ~/tianxing_team/oneclick_voice_20261016/start_exclusive.sh
