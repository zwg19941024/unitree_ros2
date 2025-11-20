import asyncio
import cv2
import argparse
import time
import logging

import requests
from aiortc import RTCPeerConnection, VideoStreamTrack, RTCSessionDescription
from aiortc.contrib.media import MediaPlayer
from av import VideoFrame
# 在创建RTCPeerConnection前添加
from aiortc.rtcrtpsender import RTCRtpSender
RTCRtpSender.MIN_BITRATE = 100_000  # 100 kbps
RTCRtpSender.MAX_BITRATE = 500_000  # 500 kbps

# 设置日志
logging.basicConfig(level=logging.INFO)
logger = logging.getLogger(__name__)

# Custom VideoStreamTrack that reads video from GStreamer stream
class GStreamerVideoStreamTrack(VideoStreamTrack):
    def __init__(self, gstreamer_pipeline):
        super().__init__()
        print(f"初始化GStreamer管道: {gstreamer_pipeline}")
        self.cap = cv2.VideoCapture(gstreamer_pipeline, cv2.CAP_GSTREAMER)
        if not self.cap.isOpened():
            print(f"错误：无法打开GStreamer管道")
            # 尝试显示更详细的错误
            import subprocess
            result = subprocess.run(['gst-inspect-1.0', 'nvv4l2decoder'], 
                                   capture_output=True, text=True)
            print(f"检查nvv4l2decoder: {result.stdout}")
            raise RuntimeError("GStreamer管道初始化失败")
        print("GStreamer管道成功初始化")
        # 添加帧率控制
        self.frame_interval = 1 / 30  # 假设目标帧率为30fps
        self.last_frame_time = 0
        # 添加缓存上一帧
        self.last_frame = None
        # 添加连接状态标志
        self.is_connected = True

    async def recv(self):
        try:
            # 帧率控制
            current_time = asyncio.get_event_loop().time()
            if current_time - self.last_frame_time < self.frame_interval:
                # 如果距离上次发送帧的时间不够，返回上一帧
                if self.last_frame is not None:
                    pts, time_base = await self.next_timestamp()
                    self.last_frame.pts = pts
                    self.last_frame.time_base = time_base
                    return self.last_frame
            
            # 读取新帧
            ret, frame = self.cap.read()
            if not ret:
                logger.warning("无法从GStreamer管道读取帧")
                self.is_connected = False
                raise Exception("Failed to read frame from GStreamer pipeline.")
            
            # 可以考虑在这里添加帧的缩放处理，减小分辨率
            frame = cv2.resize(frame, (640, 360))  # 降低分辨率
            
            # 转换为WebRTC视频帧
            video_frame = VideoFrame.from_ndarray(frame, format="bgr24")
            pts, time_base = await self.next_timestamp()
            video_frame.pts = pts
            video_frame.time_base = time_base
            
            # 更新时间戳和缓存帧
            self.last_frame_time = current_time
            self.last_frame = video_frame
            self.is_connected = True
            
            return video_frame
        except Exception as e:
            logger.error(f"GStreamerVideoStreamTrack recv error: {e}")
            self.is_connected = False
            raise

    def __del__(self):
        # Release GStreamer resources
        self.cap.release()

    def get_connection_status(self):
        return self.is_connected

class VideoStream(VideoStreamTrack):
    def __init__(self, video_source: str):
        super().__init__()
        self.player = MediaPlayer(video_source)

    async def recv(self):
        frame = await self.player.video.recv()
        return frame


class CameraStream(VideoStreamTrack):
    def __init__(self, camera_index: int = 0):
        super().__init__()
        print("camera_index", camera_index)
        self.cap = cv2.VideoCapture(camera_index)
        if not self.cap.isOpened():
            raise RuntimeError("Cannot open the camera")

    async def recv(self):
        ret, frame = self.cap.read()
        if not ret:
            return None

        frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        frame = VideoFrame.from_ndarray(frame, format="rgb24")
        pts, time_base = await self.next_timestamp()
        frame.pts = pts
        frame.time_base = time_base
        return frame


async def run_webrtc(url = 'http://47.96.170.89:8000/rtc/v1/whip/?app=live', robot_id = '019738a3-18db-7141-9610-5c3ae1cc2a67_1', eip = '47.96.170.89:8007'):
    max_retries = 5
    retry_count = 0
    retry_delay = 5  # 重试延迟秒数
    
    while retry_count < max_retries:
        try:
            logger.info(f"尝试建立WebRTC连接 (尝试 {retry_count + 1}/{max_retries})")
            
            pc = RTCPeerConnection()
            
            # 添加连接状态监听器
            @pc.on("connectionstatechange")
            async def on_connectionstatechange():
                logger.info(f"WebRTC连接状态变化: {pc.connectionState}")
                if pc.connectionState == "closed":
                    logger.error("WebRTC连接失败")
                elif pc.connectionState == "disconnected":
                    logger.warning("WebRTC连接断开")
                elif pc.connectionState == "connected":
                    logger.info("WebRTC连接成功建立")
            
            @pc.on("iceconnectionstatechange")
            async def on_iceconnectionstatechange():
                logger.info(f"ICE连接状态变化: {pc.iceConnectionState}")
                if pc.iceConnectionState == "closed":
                    logger.error("ICE连接失败")
            
            @pc.on("icegatheringstatechange")
            async def on_icegatheringstatechange():
                logger.info(f"ICE收集状态变化: {pc.iceGatheringState}")
            
            # 优化GStreamer管道
            gstreamer_str = (
                "udpsrc address=230.1.1.1 port=1720 multicast-iface=eth0 ! "
               "queue ! application/x-rtp, media=video, encoding-name=H264 ! rtph264depay ! "
               "queue ! h264parse ! queue ! "
               "nvv4l2decoder ! nvvidconv ! "
               "video/x-raw,width=800,height=450,format=BGRx ! "
               "queue ! videoconvert ! video/x-raw,format=BGR ! "
               "appsink drop=1 max-buffers=1 sync=false"
            )

            camera_source = GStreamerVideoStreamTrack(gstreamer_str)
            pc.addTransceiver(trackOrKind=camera_source, direction='sendonly')

            offer = await pc.createOffer()
            await pc.setLocalDescription(offer)

            headers = {'Content-Type': 'application/sdp'}
            url_whip = url + '&stream=' + robot_id + '&eip=' + eip
            
            # 添加超时处理
            try:
                response = requests.request("POST", url_whip, headers=headers, data=offer.sdp, timeout=10)
                response.raise_for_status()  # 检查HTTP错误
                answer_sdp = response.text
                logger.info("成功获取SDP应答")
            except requests.exceptions.RequestException as e:
                logger.error(f"WHIP服务器请求失败: {e}")
                raise

            print(answer_sdp)

            await pc.setRemoteDescription(RTCSessionDescription(
                type='answer',
                sdp=answer_sdp
            ))
            
            # 等待连接建立
            await asyncio.sleep(2)
            
            # 监控连接状态
            last_heartbeat = time.time()
            heartbeat_interval = 10  # 心跳间隔10秒
            
            while True:
                current_time = time.time()
                
                # 检查连接状态
                if pc.connectionState == "closed" or pc.connectionState == "disconnected":
                    logger.error(f"WebRTC连接状态异常: {pc.connectionState}")
                    break
                
                # 检查ICE连接状态
                if pc.iceConnectionState == "closed":
                    logger.error("ICE连接失败")
                    break
                
                # 检查视频源连接状态
                if not camera_source.get_connection_status():
                    logger.warning("视频源连接异常")
                    break
                
                # 心跳检测
                if current_time - last_heartbeat > heartbeat_interval:
                    logger.info(f"WebRTC连接状态: {pc.connectionState}, ICE状态: {pc.iceConnectionState}")
                    last_heartbeat = current_time
                
                await asyncio.sleep(1)
            
            # 清理连接
            await pc.close()
            logger.info("WebRTC连接已关闭")
            
        except Exception as e:
            logger.error(f"WebRTC连接错误: {e}")
            retry_count += 1
            
            if retry_count < max_retries:
                logger.info(f"等待 {retry_delay} 秒后重试...")
                await asyncio.sleep(retry_delay)
                retry_delay = min(retry_delay * 2, 60)  # 指数退避，最大60秒
            else:
                logger.error(f"达到最大重试次数 ({max_retries})，停止重试")
                break
    
    logger.error("WebRTC服务停止")


if __name__ == "__main__":
    # Create command line argument parser
    parser = argparse.ArgumentParser(description='WebRTC WHIP Service')
    parser.add_argument('--url', type=str, 
                      default='http://47.96.170.89:8000/rtc/v1/whip/?app=live',
                      help='WHIP server URL')
    parser.add_argument('--robot-id', type=str,
                      default='019738a3-18db-7141-9610-5c3ae1cc2a67_1',
                      help='Robot ID')
    parser.add_argument('--eip', type=str,
                      default='47.96.170.89:8007',
                      help='EIP address and port')

    args = parser.parse_args()
    
    print(args)
    
    # Use parsed parameters to run service
    asyncio.run(run_webrtc(url=args.url, robot_id=args.robot_id, eip=args.eip))
