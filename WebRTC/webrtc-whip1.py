from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.go2.video.video_client import VideoClient

import asyncio
import cv2
import argparse
import numpy as np

import requests
from aiortc import RTCPeerConnection, VideoStreamTrack, RTCSessionDescription
from aiortc.contrib.media import MediaPlayer
from av import VideoFrame

from aiortc.rtcrtpsender import RTCRtpSender
RTCRtpSender.MIN_BITRATE = 500_000  # 500 kbps
RTCRtpSender.MAX_BITRATE = 2_000_000  # 2 Mbps

class CameraStreamTrack(VideoStreamTrack):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.client = VideoClient()
        self.client.SetTimeout(3.0)
        self.client.Init()

        code, data = self.client.GetImageSample()
        if code != 0:
            print("初始化获取图像样本失败，错误码:", code)
            return 
        print("CameraStreamTrack 初始化成功")

    async def recv(self):
        
        await asyncio.sleep(1 / 10)
        code, data = self.client.GetImageSample()
        if code != 0:
            print(f"获取图像样本失败，错误码: {code}")
            return await self.recv()
        image_data = np.frombuffer(bytes(data), dtype=np.uint8)
        image = cv2.imdecode(image_data, cv2.IMREAD_COLOR)
        
        # 调整图像尺寸，解决MB size警告
        image = cv2.resize(image, (640, 360))
        
        # 使用正确格式的图像创建视频帧
        frame = VideoFrame.from_ndarray(image, format="bgr24")
        
        pts, time_base = await self.next_timestamp()
        frame.pts = pts
        frame.time_base = time_base
        return frame

async def run_webrtc(url = 'http://47.96.170.89:8000/rtc/v1/whip/?app=live', robot_id = '0196c9ad-fba5-702b-a6f3-0cb098273563', eip = '47.96.170.89:8007'):
    pc = RTCPeerConnection()
    
    # 优化GStreamer管道
    # gstreamer_str = (
    #     "udpsrc address=230.1.1.1 port=1720 multicast-iface=eth0 ! "
    #     "application/x-rtp, media=video, encoding-name=H264 ! rtph264depay ! h264parse ! "
    #     "avdec_h264 ! videoconvert ! "
    #     "videoscale ! video/x-raw,width=640,height=360,format=BGR,framerate=30/1 ! "
    #     "appsink drop=1 max-buffers=1 sync=false"
    # )
    # gstreamer_str = (
    #     "udpsrc address=230.1.1.1 port=1720 multicast-iface=eth0 ! "
    #     "application/x-rtp, media=video, encoding-name=H264 ! rtph264depay ! h264parse ! "
    #     "nvv4l2decoder ! nvvidconv ! "
    #     "video/x-raw,format=BGRx ! "
    #     "videoconvert ! video/x-raw,format=BGR ! "
    #     "appsink drop=1 max-buffers=1 sync=false"
    # )
    gstreamer_str = (
       "udpsrc address=230.1.1.1 port=1720 multicast-iface=eth0 ! "
       "queue ! application/x-rtp, media=video, encoding-name=H264 ! rtph264depay ! "
       "queue ! h264parse ! queue ! "
       "nvv4l2decoder ! nvvidconv ! "
       "video/x-raw,width=800,height=450,format=BGRx ! "
       "queue ! videoconvert ! video/x-raw,format=BGR ! "
       "appsink drop=1 max-buffers=1 sync=false"
   )

    camera_source = CameraStreamTrack()
    pc.addTransceiver(trackOrKind=camera_source, direction='sendonly')

    offer = await pc.createOffer()
    await pc.setLocalDescription(offer)

    headers = {'Content-Type': 'application/sdp'}
    url_whip = url + '&stream=' + robot_id + '&eip=' + eip
    answer = requests.request("POST", url_whip, headers=headers, data=offer.sdp)
    answer_sdp = answer.text

    print(answer_sdp)

    await pc.setRemoteDescription(RTCSessionDescription(
        type='answer',
        sdp=answer_sdp
    ))
    
    while True:
        await asyncio.sleep(1)

if __name__ == "__main__":
    ChannelFactoryInitialize(0)
    # Create command line argument parser
    parser = argparse.ArgumentParser(description='WebRTC WHIP Service')
    parser.add_argument('--url', type=str, 
                      default='http://47.96.170.89:8000/rtc/v1/whip/?app=live',
                      help='WHIP server URL')
    parser.add_argument('--robot-id', type=str,
                      default='0196c9ad-fba5-702b-a6f3-0cb098273563',
                      help='Robot ID')
    parser.add_argument('--eip', type=str,
                      default='47.96.170.89:8007',
                      help='EIP address and port')

    args = parser.parse_args()
    
    print(args)
    
    # Use parsed parameters to run service
    asyncio.run(run_webrtc(url=args.url, robot_id=args.robot_id, eip=args.eip))
    