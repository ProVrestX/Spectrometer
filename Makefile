all: app

.PHONY: app video photo frames
	setting setting_show setting_reset
	sum sum16 mean norm background

app:
	python3 main.py

video:
	ffplay -f v4l2 -input_format yuyv422 -video_size 640x480 -framerate 30 /dev/video2

photo:
	ffmpeg -y -f v4l2 -input_format yuyv422 -video_size 1280x720 -framerate 30 -i /dev/video2 -frames:v 1 photo.png && ffplay photo.png

frames:
	mkdir -p frames
	ffmpeg -y -f v4l2 -input_format yuyv422 -video_size 1280x720 -framerate 30 -i /dev/video2 -frames:v 16 frames/frame_%02d.png

setting:
	sudo python3 camera_settings_libuvc.py

setting_show:
	sudo python3 camera_settings_libuvc.py --show

setting_reset:
	sudo python3 camera_settings_libuvc.py --reset

sum:
	python3 sum_photos.py frames --mode sum

sum16:
	python3 sum_photos.py frames --mode sum16

mean:
	python3 sum_photos.py frames --mode mean

norm:
	python3 sum_photos.py frames --mode normalize

background:
	mkdir -p background
	ffmpeg -y -f v4l2 -input_format yuyv422 -video_size 1280x720 -framerate 30 -i /dev/video2 -frames:v 30 background/frame_%02d.png
	python3 sum_photos.py background --mode mean -o background.png