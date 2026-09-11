
dev=video1
if [ -n "$1" ]; then
	dev=$1
fi
if [ -z "$2" ]; then
	echo "no output file given, exit."
	exit 1
fi

# ddprint@um2-1:~$ arecord -L|grep plug
# plughw:CARD=Intel,DEV=0
# plughw:CARD=for,DEV=0
# plughw:CARD=HD3000,DEV=0

audio=""
if [ "$dev" == "video2" ]; then
	audio="-f alsa -i plughw:CARD=HD3000,DEV=0"
fi

# exec mpv av://v4l2:/dev/$dev --untimed -o x.avi  --no-correct-pts
# exec mpv av://v4l2:/dev/$dev -o $2
# mpv av://v4l2:/dev/$dev -o $2 --fps=1
# mpv av://v4l2:/dev/$dev -o $2 --demuxer-lavf-format=video4linux2 --demuxer-lavf-o input_format=mjpeg --demuxer-lavf-o video_size=320x240 
# mpv av://v4l2:/dev/$dev -o $2 --demuxer-lavf-format=video4linux2 --demuxer-lavf-o input_format=mjpeg --demuxer-lavf-o video_size=320x240 
# ffmpeg -i /dev/$dev $2 -framerate 10
# ffmpeg -y -framerate 20 -video_size 640x480 -i /dev/$dev $2.avi
# ffmpeg -y -video_size 320x240 -i /dev/$dev $2.avi
ffmpeg -y -video_size 424x240 -i /dev/$dev $2.avi $audio

