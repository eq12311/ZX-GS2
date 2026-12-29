#!/usr/bin/env python3
import serial as pyserial
import serial.tools.list_ports
import time
import threading
import serial
import config

# 目标设备指纹: FT232 USB转串口模块 (lsusb 中显示为 ID 0403:6001)
TARGET_VID = 0x0403
TARGET_PID = 0x6001


def find_target_port():
    """
    方案一: 自动查找目标 FT232 设备对应的端口号。
    通过 VID/PID 指纹匹配, 不依赖动态分配的 /dev/ttyUSBx 编号,
    无论重启、换USB口, 只要设备插着就能找到。
    """
    for port in serial.tools.list_ports.comports():
        if port.vid == TARGET_VID and port.pid == TARGET_PID:
            config.log.logger.info('found target device, port: {}'.format(port.device))
            return port.device
    return None


# 夹爪行程（RG75-300 = 75mm；RG52-050 改成 52）
GRIPPER_STROKE_MM = 75.0

# ===== 串口通信故障保护（2026-12-29：FT232R USB掉线/读端点EPIPE stall -32）=====
# 连续多少个“完整事务”(每次事务内部已重试 retry 次)失败后判定为通信故障并上报；
# 未达上限前每次失败都会自动关闭并按 VID/PID 重新打开串口，用于清除 FT232R 的
# bulk-IN EPIPE(-32) stall（等价于重启程序重新打开串口的效果）。
SERIAL_MAX_CONSEC_FAIL = 3
SERIAL_FAULT_CODE = 20032          # 上报 RCS 的夹爪串口通信故障码


def crc16_modbus(data):
    """Modbus-RTU CRC16，返回 (低字节, 高字节)。"""
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFF, (crc >> 8) & 0xFF


def gap_to_pos(gap_mm, stroke_mm=GRIPPER_STROKE_MM):
    """开口(mm) -> 位置值(0~255)：0=完全张开，255=完全闭合。"""
    gap_mm = max(0.0, min(float(stroke_mm), float(gap_mm)))
    return int(round(255.0 * (1.0 - gap_mm / float(stroke_mm))))


class serialdemo(threading.Thread):
    # 进程内单例：robot.py 会创建两个 SingleAction 实例（singleAction / singleAction_fan），
    # 若各自 new 一个 serialdemo 会重复打开同一个 FT232R 串口（两个 fd），关闭其中一个时
    # tty 不会 hangup，FTDI 的 stall URB 也清不掉。改为共享同一实例/同一句柄/同一把锁。
    _instance = None
    _instance_lock = threading.Lock()

    def __new__(cls, *args, **kwargs):
        with cls._instance_lock:
            if cls._instance is None:
                cls._instance = object.__new__(cls)
            return cls._instance

    def __init__(self):
        if getattr(self, '_inited', False):
            return
        super().__init__(name="visualConnect")
        self.ser = None
        self.count = 0
        print("PySerial version:", pyserial.VERSION)  # 这里应该输出版本号

        # 通信故障保护状态
        self.comm_fault = None      # 连续失败达到上限后置位(dict)，由 ActionSingle 转成 MotionFault 上报
        self._consec_fail = 0       # 连续失败的事务次数（任一事务成功即清零）
        self._reopen_count = 0      # 自动重开串口次数（统计用）

        # 方案一: 动态查找 FT232 端口, 替代原来写死的 '/dev/ttyUSB6'
        port = find_target_port()
        if port is None:
            msg = ('FT232 device (VID=0x0403, PID=0x6001) not found, '
                   'please check the USB connection')
            config.log.logger.info(msg)
            raise RuntimeError(msg)

        self.ser = self._open_serial(port)

        # 串口互斥锁（持续撑开线程与主流程共用同一个串口）
        self.lock = threading.Lock()
        # 持续撑开相关
        self._holdOpen = False
        self._holdGap = 75.0
        self._holdInterval = 1.0
        self._holdThread = None
        self._holdCount = 0        # 已重复撑开次数
        self._holdBasePos = None   # 首次撑开(碰到物体后)的位置值, 作为对比基准
        self._holdBaseGap = None   # 首次撑开(碰到物体后)的实际开口 mm
        self._holdDeadline = None  # 持续撑开的截止时刻(None=一直撑到闭合指令)
        self._inited = True

    @staticmethod
    def _open_serial(port):
        ser = pyserial.Serial(port, baudrate=115200, bytesize=serial.EIGHTBITS, parity=serial.PARITY_NONE, stopbits=serial.STOPBITS_ONE, timeout=1)
        ser.reset_input_buffer()
        return ser

    # ---------- 串口通信故障保护 ----------
    def _note_tx_ok_locked(self):
        """一次完整事务成功（已持有 self.lock）：连续失败计数清零。"""
        n = getattr(self, '_consec_fail', 0)
        if n:
            config.log.logger.info('夹爪串口通信恢复正常(此前连续失败{}次)'.format(n))
        self._consec_fail = 0

    def _reopen_locked(self, reason=''):
        """关闭并重新打开 FT232R 串口（已持有 self.lock）。按 VID/PID 重新查找，兼容 ttyUSB 编号变化。"""
        self._reopen_count = getattr(self, '_reopen_count', 0) + 1
        n = self._reopen_count
        old = getattr(self, 'ser', None)
        self.ser = None
        if old is not None:
            try:
                old.close()
            except Exception as e:
                config.log.logger.info('夹爪串口关闭旧句柄异常:{}'.format(str(e)))
        try:
            port = find_target_port()
            if port is None:
                config.log.logger.info('夹爪串口自动重开失败(第{}次, 原因:{}): 未找到 FT232R(0403:6001) USB设备'.format(n, reason))
                return False
            self.ser = self._open_serial(port)
            config.log.logger.info('夹爪串口已自动重开(第{}次, 原因:{}): {}'.format(n, reason, port))
            return True
        except Exception as e:
            self.ser = None
            config.log.logger.info('夹爪串口自动重开异常(第{}次, 原因:{}): {}'.format(n, reason, str(e)))
            return False

    def _note_tx_fail_locked(self, what, detail=''):
        """一次完整事务失败（已持有 self.lock）：累计连续失败次数；
        未达上限则自动重开串口，达到上限则锁存 comm_fault 由上层上报 MotionFault。"""
        if getattr(self, 'comm_fault', None) is not None:
            return
        self._consec_fail = getattr(self, '_consec_fail', 0) + 1
        n = self._consec_fail
        config.log.logger.info('夹爪串口通信失败: {} 连续第{}/{}次 ({})'.format(what, n, SERIAL_MAX_CONSEC_FAIL, detail))
        if n >= SERIAL_MAX_CONSEC_FAIL:
            self.comm_fault = {
                'code': SERIAL_FAULT_CODE,
                'stage': 'gripper_serial',
                'explain': '夹爪串口连续{}次通信失败(最后:{} {})，请检查FT232R USB转串口/RS485/夹爪供电'.format(n, what, detail),
            }
            self._holdOpen = False
            self._holdDeadline = None
            config.log.logger.info('!!! 夹爪串口通信故障: 连续{}次失败(最后:{} {}) code={} -> 置通信故障标志, 由ActionSingle上报MotionFault并终止当前任务'.format(
                n, what, detail, SERIAL_FAULT_CODE))
            return
        self._reopen_locked('{}失败'.format(what))

    #开始持续撑开：每 interval 秒重新下发一次张开指令，直到 stopHoldOpen() 或被闭合指令打断
    def startHoldOpen(self, gap_mm=None, interval=1.0):
        if gap_mm is not None:
            self._holdGap = float(gap_mm)
        self._holdInterval = float(interval)
        self._holdOpen = True
        self._holdCount = 0
        self._holdBasePos = None
        self._holdBaseGap = None
        self._holdDeadline = None   # 默认不限时长, 需要限时用 setHoldTimeout()
        if self._holdThread is None or not self._holdThread.is_alive():
            self._holdThread = threading.Thread(target=self._holdLoop, name='GripperHold', daemon=True)
            self._holdThread.start()
        config.log.logger.info('夹爪持续撑开: 已启动 目标{}mm 间隔{}s'.format(self._holdGap, self._holdInterval))

    #限制当前持续撑开的时长(秒)：到点自动停止；seconds=None 或 <=0 表示不限时
    def setHoldTimeout(self, seconds):
        if seconds is None or float(seconds) <= 0:
            self._holdDeadline = None
            config.log.logger.info('夹爪持续撑开: 取消限时, 一直撑到闭合指令')
        else:
            self._holdDeadline = time.time() + float(seconds)
            config.log.logger.info('夹爪持续撑开: 限时{}s, 到点自动停止'.format(seconds))

    #停止持续撑开
    def stopHoldOpen(self):
        if self._holdOpen:
            config.log.logger.info('夹爪持续撑开: 已停止 共重复{}次'.format(self._holdCount))
        self._holdOpen = False
        self._holdDeadline = None

    def _holdLoop(self):
        while True:
            time.sleep(self._holdInterval)
            if not self._holdOpen:
                continue
            if getattr(self, 'comm_fault', None) is not None:
                self._holdOpen = False
                continue
            if self._holdDeadline is not None and time.time() >= self._holdDeadline:
                config.log.logger.info('夹爪持续撑开: 到达设定时长, 自动停止 共重复{}次'.format(self._holdCount))
                self.stopHoldOpen()
                continue
            try:
                self._holdCount += 1
                self._write_pos(gap_to_pos(self._holdGap))
                s = self.readStatus()
                if s is None:
                    config.log.logger.info('夹爪持续撑开: 第{}次 目标{}mm 读取位置失败'.format(
                        self._holdCount, self._holdGap))
                    continue
                cur_pos = s['pos']
                cur_gap = s['gap_mm']
                if self._holdBasePos is None:
                    # 第一条撑开指令后已过 interval 秒，夹爪此时基本已顶到物体，作为基准
                    self._holdBasePos = cur_pos
                    self._holdBaseGap = cur_gap
                    config.log.logger.info(
                        '夹爪持续撑开: 首次撑开(基准) 目标{}mm 当前pos={} 实际开口={}mm'.format(
                            self._holdGap, cur_pos, cur_gap))
                else:
                    dpos = cur_pos - self._holdBasePos
                    dgap = cur_gap - self._holdBaseGap
                    if dpos < 0:
                        trend = '继续向外撑开'
                    elif dpos > 0:
                        trend = '向内退回'
                    else:
                        trend = '无变化(顶住)'
                    config.log.logger.info(
                        '夹爪持续撑开: 第{}次 目标{}mm 当前pos={} 实际开口={}mm | '
                        '首次pos={} 开口={}mm | 相比首次 pos差={} 开口差={:+.2f}mm | {}'.format(
                            self._holdCount, self._holdGap, cur_pos, cur_gap,
                            self._holdBasePos, self._holdBaseGap,
                            dpos, dgap, trend))
            except Exception as e:
                config.log.logger.info('夹爪持续撑开异常:{}'.format(str(e)))

    #夹爪使能1：写寄存器 0x03E8 = 0x0000，读 8 字节 Modbus 应答
    def WriteHoldingRegistersk1(self, retry=3):
        data = [0x09,0x10,0x03,0xE8,0x00,0x01,0x02,0x00,0x00,0xE5,0xB8]
        expect = bytes([0x09,0x10,0x03,0xE8,0x00,0x01,0x80,0xF1])
        with self.lock:
            if getattr(self, 'comm_fault', None) is not None:
                return False
            if self.ser is None:
                self._note_tx_fail_locked('使能1', '串口未打开')
                return False
            for _ in range(retry):
                try:
                    self.ser.reset_input_buffer()   # 清掉上一次/其它指令残留的回包，防止粘包
                    self.ser.write(bytes(data))     # 只发一次
                    line = self.ser.read(8)
                    if line == expect:
                        config.log.logger.info('recv data:{}'.format(line))
                        self._note_tx_ok_locked()
                        return True
                    config.log.logger.info('recv data error:{}'.format(line))
                except Exception as e:
                    config.log.logger.info('modifyOutput error:{}'.format(str(e)))
                    time.sleep(0.05)
            self._note_tx_fail_locked('使能1', '重试{}次无有效应答'.format(retry))
        return False

    #夹爪使能2：写寄存器 0x03E8 = 0x0001，读 8 字节 Modbus 应答
    def WriteHoldingRegistersk2(self, retry=3):
        data = [0x09,0x10,0x03,0xE8,0x00,0x01,0x02,0x00,0x01,0x24,0x78]
        expect = bytes([0x09,0x10,0x03,0xE8,0x00,0x01,0x80,0xF1])
        with self.lock:
            if getattr(self, 'comm_fault', None) is not None:
                return False
            if self.ser is None:
                self._note_tx_fail_locked('使能2', '串口未打开')
                return False
            for _ in range(retry):
                try:
                    self.ser.reset_input_buffer()
                    self.ser.write(bytes(data))
                    line = self.ser.read(8)
                    if line == expect:
                        config.log.logger.info('recv data:{}'.format(line))
                        self._note_tx_ok_locked()
                        return True
                    config.log.logger.info('recv data error:{}'.format(line))
                except Exception as e:
                    config.log.logger.info('modifyOutput error:{}'.format(str(e)))
                    time.sleep(0.05)
            self._note_tx_fail_locked('使能2', '重试{}次无有效应答'.format(retry))
        return False

    #下发目标位置（0x03E8 起 3 个寄存器：控制 0x0009 / 位置 / 速度力 0xFFFF）
    def _write_pos(self, pos, retry=3):
        pos = max(0, min(255, int(pos)))
        data = [0x09, 0x10, 0x03, 0xE8, 0x00, 0x03, 0x06,
                0x00, 0x09, pos, 0x00, 0xFF, 0xFF]
        lo, hi = crc16_modbus(bytes(data))
        data += [lo, hi]
        with self.lock:
            if getattr(self, 'comm_fault', None) is not None:
                return False
            if self.ser is None:
                self._note_tx_fail_locked('写位置pos={}'.format(pos), '串口未打开')
                return False
            for _ in range(retry):
                try:
                    self.ser.reset_input_buffer()
                    self.ser.write(bytes(data))
                    line = self.ser.read(8)
                    if len(line) == 8 and line[0] == 0x09 and line[1] == 0x10:
                        l2, h2 = crc16_modbus(line[:6])
                        if line[6] == l2 and line[7] == h2:
                            config.log.logger.info('recv data:{}'.format(data))
                            self._note_tx_ok_locked()
                            return True
                    config.log.logger.info('recv data error:{}'.format(line))
                except Exception as e:
                    config.log.logger.info('modifyOutput error:{}'.format(str(e)))
                    time.sleep(0.05)
            self._note_tx_fail_locked('写位置pos={}'.format(pos), '重试{}次无有效应答'.format(retry))
        return False

    #直接写位置值 0~255（0=完全张开，255=完全闭合）
    def writePos(self, pos):
        self.stopHoldOpen()   # 收到闭合类指令，停止持续撑开
        return self._write_pos(pos)

    #读取状态寄存器（0x07D0~0x07D2：夹爪状态 / 故障+位置 / 速度+电流）
    def _read_status_regs(self, retry=2):
        req = [0x09, 0x04, 0x07, 0xD0, 0x00, 0x03]
        lo, hi = crc16_modbus(bytes(req))
        req += [lo, hi]
        with self.lock:
            if getattr(self, 'comm_fault', None) is not None:
                return None
            if self.ser is None:
                self._note_tx_fail_locked('读状态', '串口未打开')
                return None
            for _ in range(retry):
                try:
                    self.ser.reset_input_buffer()
                    self.ser.write(bytes(req))
                    line = self.ser.read(11)   # 从站+功能码+字节数+6数据+CRC
                    if len(line) >= 11 and line[0] == 0x09 and line[1] == 0x04:
                        l2, h2 = crc16_modbus(line[:9])
                        if line[9] == l2 and line[10] == h2:
                            self._note_tx_ok_locked()
                            return ((line[3] << 8) | line[4],
                                    (line[5] << 8) | line[6],
                                    (line[7] << 8) | line[8])
                    config.log.logger.info('read status error:{}'.format(line))
                except Exception as e:
                    config.log.logger.info('read status exception:{}'.format(str(e)))
                    time.sleep(0.05)
            self._note_tx_fail_locked('读状态', '重试{}次无有效应答'.format(retry))
        return None

    #读取夹爪状态（含实际开口）
    def readStatus(self):
        regs = self._read_status_regs()
        if regs is None:
            return None
        st, r1, r2 = regs
        pos = (r1 >> 8) & 0xFF
        return {
            'enabled': st & 0x01,
            'gto': (st >> 3) & 0x01,
            'sta': (st >> 4) & 0x03,
            'obj': (st >> 6) & 0x03,
            'fault': r1 & 0xFF,
            'pos': pos,
            'gap_mm': round(GRIPPER_STROKE_MM * (1.0 - pos / 255.0), 1),
            'speed': r2 & 0xFF,
            'current': r2 >> 8,
        }

    #读取实际开口（mm），读失败返回 None
    def readGapMm(self):
        s = self.readStatus()
        return None if s is None else s['gap_mm']

    #关闭夹爪（默认夹到 10mm 开口）
    def WriteHoldingRegistersg(self, gap_mm=10):
        """关闭夹爪，可指定目标开口。
        用法：
            self.serialdemo.WriteHoldingRegistersg()        # 默认夹到 10mm 开口
            self.serialdemo.WriteHoldingRegistersg(60)      # 夹到 60mm 开口（夹 60mm 纱锭）
        参数：
            gap_mm: 两指之间的目标开口 0~75mm（RG75-300 行程 75）
                    夹物体时建议比物体尺寸再小 2~3mm，便于稳定检测到"夹到"
        报文：
            09 10 03E8 0003 06 0009 <pos>00 FFFF <CRC>
        """
        self.stopHoldOpen()   # 收到闭合指令，停止持续撑开
        return self._write_pos(gap_to_pos(gap_mm))

    #打开夹爪（默认开到 75mm 开口）
    def WriteHoldingRegistersk(self, gap_mm=75.0):
        """打开夹爪，可指定目标开口。
        用法：
            self.serialdemo.WriteHoldingRegistersk()        # 默认开到 75mm（最大）
            self.serialdemo.WriteHoldingRegistersk(70)      # 开到 70mm 开口
        参数：
            gap_mm: 两指之间的目标开口 0~75mm（RG75-300 行程 75）
        说明：
            张开成功后会启动"持续撑开"线程，每 1s 再下发一次同样的张开指令
            （碰到纱锭内壁停下后会被反复重新撑开），直到收到闭合指令自动停止
            日志会记录首次撑开(碰到物体后)的位置与实际开口，以及每次重复撑开与首次的差值
        报文：
            09 10 03E8 0003 06 0009 <pos>00 FFFF <CRC>
        """
        ret = self._write_pos(gap_to_pos(gap_mm))
        if ret:
            self.startHoldOpen(gap_mm)
        return ret

        #finally:
         #   if self.ser is not None:
          #      self.ser.close()  # 关闭串口
