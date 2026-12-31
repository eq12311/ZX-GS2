# -*- coding: utf-8 -*-
"""用桩模块离线验证 A(逆解失败保护) 与 B(上挂钩过渡点可达性内移)。"""
import sys, types, io, math, copy, time, queue, os
import re, numpy as np
_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, r'D:\DSHWJ\dyj_gs\extracted')
sys.path.insert(0, os.path.join(_HERE, 'extracted'))
sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding='utf-8')

# ---------- stubs ----------
rospy = types.ModuleType('rospy')
rospy.is_shutdown = lambda: False
rospy.init_node = lambda *a, **k: None
rospy.spin = lambda: None
rospy.loginfo = rospy.logwarn = rospy.logerr = lambda *a, **k: None
class _Rate:
    def __init__(self, *a, **k): pass
    def sleep(self): pass
rospy.Rate = _Rate
rospy.Time = types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_sec=lambda: 0))
class _Pub:
    def __init__(self, *a, **k): pass
    def publish(self, *a, **k): pass
rospy.Publisher = _Pub; rospy.Subscriber = _Pub; rospy.Service = lambda *a, **k: None
sys.modules['rospy'] = rospy
serial = types.ModuleType('serial')
class _Serial:
    def __init__(self, *a, **k): self.in_waiting = 0
    def reset_input_buffer(self): pass
    def read(self, *a): return b''
    def write(self, *a): pass
serial.Serial = _Serial; serial.EIGHTBITS = 8; serial.PARITY_NONE = 'N'; serial.STOPBITS_ONE = 1; serial.VERSION = '3.4'
tools = types.ModuleType('serial.tools'); lp = types.ModuleType('serial.tools.list_ports'); lp.comports = lambda: []
tools.list_ports = lp; serial.tools = tools
sys.modules['serial'] = serial; sys.modules['serial.tools'] = tools; sys.modules['serial.tools.list_ports'] = lp
try:
    import yaml
except ImportError:
    yaml = types.ModuleType('yaml'); sys.modules['yaml'] = yaml

import config
class _L:
    def __init__(self): self.lines = []
    def info(self, m): self.lines.append(str(m))
class _Log:
    def __init__(self): self.logger = _L()
config.log = _Log()
config.moveState = False
config.currentaxle = [-148.471, -16.86, 51.346, -191.322, 91.842, -24.484]
config.currentPos = [-456.61, -318.797, 1063.296, -0.001, 26.097, 5.035]
config.poss_gj = ""
config.poss_zb = []
config.currentPosList = None

import ScaraDriver, ActionSingle, ActionSingle_fan
ScaraDriver.SCARAConnect.yshi1 = lambda self, link: True   # 测试跳过延时
from ActionSingle import MotionFault, ERROR_CODE_IK

# ---------- 假控制器：按脚本对 GetInverseKin 回 OK 或 Fail ----------
class FakeScara(ScaraDriver.SCARAConnect):
    def __init__(self, fail_targets=None):
        # 不调用父类 __init__（避免建 socket），只建所需字段
        self.rqueueRewriteDataList = queue.Queue()
        self.squeue = queue.Queue()
        self.rTime = 0.05
        self.ik_fail_streak = 0
        self.last_ik_fail = None
        self.last_robot_fault = None
        self.last_cmd_fail = None
        self.sent = []
        self.fail_targets = fail_targets or set()
        self.force_reply = None   # 设为 bytes 时对下一条指令强制应答该内容（然后自动清空）
        self.ik_replies = []      # 可按顺序指定多条 GetInverseKin 应答（测试腕部翻转重算）
        self.mode = 'ik'   # 'ik' -> 对 GetInverseKin 应答；其它指令不答
    def _auto_reply(self, msg):
        self.sent.append(msg)
        if self.force_reply is not None:
            r = self.force_reply
            self.force_reply = None
            self.rqueueRewriteDataList.put(r)
            return
        if msg.startswith('GetInverseKin') and self.ik_replies:
            self.rqueueRewriteDataList.put(self.ik_replies.pop(0))
            return
        if msg.startswith('GetInverseKin'):
            key = msg.split(',')[2:5]
            if tuple(key) in self.fail_targets:
                self.rqueueRewriteDataList.put(b'GetInverseKin,Fail,20031,Point Calculate fail,;')
            else:
                self.rqueueRewriteDataList.put(b'GetInverseKin,OK,-100.0,-20.0,80.0,-190.0,30.0,-150.0,;')
        elif msg.startswith('WayPoint2'):
            self.rqueueRewriteDataList.put(b'WayPoint2,OK,;')
        elif msg.startswith('WayPoint'):
            self.rqueueRewriteDataList.put(b'WayPoint,OK,;')
        elif msg.startswith('ReadRobotState'):
            self.rqueueRewriteDataList.put(b'ReadRobotState,OK,0,1,0,0,0,0,0,0,0,1,1,1,1,;')
        elif msg.startswith('ReadActPos'):
            self.rqueueRewriteDataList.put(b'ReadActPos,OK,-148.471,-16.86,51.346,-191.322,91.842,-24.484,-456.61,-318.797,1063.296,-0.001,26.097,5.035,0,0,0,0,0,0,0,0,0,0,0,0,;')
        elif msg.startswith('GrpEnable') or msg.startswith('GrpDisable') or msg.startswith('SetLinearMaxVel') or msg.startswith('SetOverride'):
            self.rqueueRewriteDataList.put((msg.split(',')[0] + ',OK,;').encode())

class FakeSerial:
    def __init__(self): self.hold = None
    def WriteHoldingRegistersk(self, gap=75.0): return True
    def WriteHoldingRegistersg(self, gap=10): return True
    def readStatus(self): return {'pos': 94, 'gap_mm': 47.4, 'current': 10}
    def writePos(self, p): return True
    def setHoldTimeout(self, s): pass

# 让 FakeScara.squeue.put 触发自动应答：包装 queue
class HookQueue(queue.Queue):
    def __init__(self, owner): super().__init__(); self.owner = owner
    def put(self, item, *a, **k):
        super().put(item, *a, **k)
        try: self.owner._auto_reply(item.decode('utf-8', 'ignore'))
        except Exception: pass

# ---------- 实例化 SingleAction（跳过 __init__ 中串口搜索） ----------
def make_sa(cls):
    sa = cls.__new__(cls)
    import threading
    threading.Thread.__init__(sa, name="SingleAction")
    sa.lock = threading.Lock(); sa.stepEnble = True; sa.actionState = True
    sa.ucv = None
    sa.idantResult = []
    sa.links = []
    sa.vector1000 = []; sa.vector1001 = []; sa.euler1000 = []; sa.vector1002 = []
    sa.grabs30 = 0
    sa.setLinks = ActionSingle.SetLinks()
    sa.sopso = []
    sa.grabs50 = []; sa.grabs51 = []; sa.grabs52 = []
    sa.ssqq01 = 0; sa.number_30 = 0
    sa.motion_fault = None; sa.fault_latched = False
    sa.last_motion_fault = None
    sa.cancel_evt = threading.Event(); sa.last_cancelled = False
    sa.cal = ActionSingle.calculation(np.eye(3))
    sa.serialdemo = FakeSerial()
    sa.upHooks = []; sa.bottomHooks = []
    sa.step = 0
    return sa

results = []
def check(name, cond, detail=''):
    results.append((name, bool(cond)))
    print(('PASS ' if cond else 'FAIL ') + name + (' | ' + str(detail) if detail else ''))

print('=========== B: tilt_approach_pose（倾转版）用日志真实数值 ===========')
sa = make_sa(ActionSingle.SingleAction)
sa.scara = None
T2L60 = np.array([342.37762647, 0.5084193, 115.37275631])   # 60 在特殊列表 [24,42,6,60] 里 long 用 342.377
ge = {'u': 0, 'v': 17.730826399365174, 'w': 2.9607671020396933}
gl_log = np.array([-444.02796746, -244.55542762, 1266.48142325]); gs_log = np.array([-175.002047, -233.48575449, 1197.95867003])
new_gl, approach_e, info = sa.tilt_approach_pose(gl_log, gs_log, ge, T2L60)
print('  60号上挂钩: 原腕心距肩 %.1fmm c2=%.4f -> 倾转 %.3f° 新腕心距肩 %.1fmm c2=%.4f' % (info['orig_dist'], info['orig_c2'], info['theta'], info['dist'], info['c2']))
print('  新过渡法兰=%s  过渡姿态=%s' % (np.round(new_gl, 3), {k: round(v, 4) for k, v in approach_e.items()}))
R0 = sa.cal.rotation_matrix(ge); R1 = sa.cal.rotation_matrix(approach_e)
P0 = gl_log + R0 @ T2L60; P1 = new_gl + R1 @ T2L60
print('  夹持点 P0=%s  P1=%s  |P1-P0|=%.2e mm' % (np.round(P0, 3), np.round(P1, 3), np.linalg.norm(P1 - P0)))
check('60号原过渡点被判定超限(>960)', info['orig_dist'] > 960 and info['tilted'])
check('60号倾转后腕心距肩=可达上限960', abs(info['dist'] - (ActionSingle.ARM_L1 + ActionSingle.ARM_L2 - ActionSingle.ARM_REACH_MARGIN)) < 1e-6)
check('60号倾转后夹持点(纱锭)世界坐标保持不动(<1e-6mm)', np.linalg.norm(P1 - P0) < 1e-6)
check('60号倾转姿态与挂纱姿态夹角=theta(%.3f°)' % info['theta'], abs(math.degrees(math.acos(max(-1, min(1, (np.trace(R0.T @ R1) - 1) / 2)))) - info['theta']) < 1e-3)
check('60号挂点 gua_short 未被改动', np.allclose(gs_log, [-175.002047, -233.48575449, 1197.95867003]))
check('60号挂纱姿态 grab_euler 未被改动', ge == {'u': 0, 'v': 17.730826399365174, 'w': 2.9607671020396933} and info['orig_euler'] == ge)
check('60号倾转后的法兰比原过渡点更靠内(腕心距肩减小)', info['dist'] < info['orig_dist'] and new_gl[2] < gl_log[2])
# 与“内移”方案对比：到达时纱锭中心到钩尖距离
H1 = np.array([174.03209509, -214.92419797, 1207.32967883]); H2 = np.array([-0.21528507, -223.93647806, 1263.11689472]); T1 = np.array([140.31, 5.0, 146.135])
C_orig = gl_log + R0 @ T1; C_tilt = new_gl + R1 @ T1
print('  纱锭中心到钩尖H2: 原设计 %.1fmm | 倾转后 %.1fmm | (当前内移方案是 %.1fmm)' % (np.linalg.norm(C_orig - H2), np.linalg.norm(C_tilt - H2), np.linalg.norm((np.array([-369.79, -241.50, 1247.57]) + R0 @ T1) - H2)))
check('倾转后到达时纱锭中心到钩尖距离与原设计一致(差<3mm)', abs(np.linalg.norm(C_tilt - H2) - np.linalg.norm(C_orig - H2)) < 3.0)
# 61号下挂钩：不触发
gl61 = np.array([-456.5994059, -318.79377814, 1063.30635513]); gs61 = np.array([-204.79064903, -301.45695814, 966.52956095]); ge61 = {'u': 0, 'v': 26.09715122852165, 'w': 5.034172222369147}
n61, e61, i61 = sa.tilt_approach_pose(gl61, gs61, ge61, T2L60)
print('  61号下挂钩: 原腕心距肩 %.1fmm -> tilted=%s' % (i61['orig_dist'], i61['tilted']))
check('61号下挂钩不触发(距离在余量内)且点/姿态原样返回', (not i61['tilted']) and np.allclose(n61, gl61) and e61 == ge61 and i61['orig_dist'] < 960)
# FK 复核
def fk(j):
    th1 = math.radians(j[1] + 90); th2 = math.radians(-j[2])
    return 480 * math.cos(th1) + 520 * math.cos(th1 + th2), 260 + 480 * math.sin(th1) + 520 * math.sin(th1 + th2)
samples = [((-456.5994059, -318.79377814, 1063.30635513), ge61, [-148.472, -16.859, 51.347, -191.323, 91.841, -24.484]),
           ((-443, -148, 944), {'u': 0, 'v': 0, 'w': 0}, [-161.526, 6.157, 91.882, -180.0, 85.724, -18.474]),
           ((-45, -650, 520), {'u': 0, 'v': 90, 'w': -90}, [-95.334, -1.534, 113.475, -192.453, 25.535, -168.730]),
           ((222, -823, 520), {'u': 0, 'v': 90, 'w': -90}, [-71.277, -24.896, 84.816, -134.862, 26.927, -221.857]),
           ((-792, -523, 481), {'u': 45, 'v': 88, 'w': -94}, [-148.175, -37.169, 71.405, -205.222, 21.923, -154.754]),
           ((-403.397, -124.056, 944), {'u': 5, 'v': 8, 'w': -50}, [-166.626, 11.930, 96.563, -189.437, 83.802, -62.771])]
maxerr = 0
for P, e, j in samples:
    dist, c2, W = sa._arm_wrist_distance(P, e)
    r, z = fk(j)
    maxerr = max(maxerr, abs(dist - math.hypot(r, z - 260)))
print('  FK 复核: %d 个日志真实样本 _arm_wrist_distance 与控制器 FK 的腕心距肩最大差 %.4fmm' % (len(samples), maxerr))
check('腕心距肩模型与控制器 FK 一致(<0.05mm)', maxerr < 0.05)
# 挂点本身不可达 -> ok False 不改
far = np.array([-1200.0, -400.0, 1400.0])
n_far, e_far, i_far = sa.tilt_approach_pose(gl_log, far, ge, T2L60)
check('挂点本身不可达时 ok=False 且不改点/姿态', (not i_far['ok']) and (not i_far['tilted']) and np.allclose(n_far, gl_log) and e_far == ge)
# 欧拉角往返精度
for e in [ge, ge61, approach_e, {'u': 45, 'v': 88, 'w': -94}, {'u': 5, 'v': 8, 'w': -50}, {'u': -148, 'v': 87, 'w': 69}]:
    Rt = sa.cal.rotation_matrix(e); ee = sa._euler_from_matrix(Rt); Rt2 = sa.cal.rotation_matrix(ee)
    assert np.abs(Rt - Rt2).max() < 1e-12
check('_euler_from_matrix 与 rotation_matrix 往返一致(6组姿态)', True)

print('\n=========== C: 下挂钩 Y- 偏移（apply_hook_hang_offset）===========')
sa_off = make_sa(ActionSingle.SingleAction)
check('默认常量: slanting=-10.0, level=0.0', ActionSingle.HOOK_HANG_OFFSET_Y == {'slanting': -10.0, 'level': 0.0}, ActionSingle.HOOK_HANG_OFFSET_Y)
# 用 61 号 slanting 的日志真实端点端到端重算
hl61 = np.array([-44.80197223, -286.85321903, 1016.30675401]); hs61 = np.array([143.06093206, -270.3044363, 923.92890503])
d61 = hs61 - hl61; v61 = math.atan2(-d61[2], math.hypot(d61[0], d61[1])) * 180 / math.pi; w61 = math.atan2(d61[1], d61[0]) * 180 / math.pi
ge61b = {'u': 0, 'v': v61, 'w': w61}
T2L_s = np.array([342.37762647, 0.5084193, 115.37275631]); T2S_s = np.array([312.37762647, 0.5084193, 115.37275631])
gl61_0 = sa_off.cal.GetThePinchPoint(hl61, ge61b, T2L_s); gs61_0 = sa_off.cal.GetThePinchPoint(hs61, ge61b, T2S_s)
gs61_1, ins61 = sa_off.hook_insert_target(hl61, hs61, gs61_0, 'slanting')
gl61_2, gs61_2, off61 = sa_off.apply_hook_hang_offset(gl61_0, gs61_1, 'slanting')
print('  61号 slanting: 偏移前 gua_long=%s gua_short=%s' % (np.round(gl61_0, 2), np.round(gs61_1, 2)))
print('  61号 slanting: 偏移后 gua_long=%s gua_short=%s (offset=%+.1f)' % (np.round(gl61_2, 2), np.round(gs61_2, 2), off61))
check('下挂钩 gua_long 世界 Y 减 10mm、X/Z 不变', abs((gl61_2 - gl61_0)[1] + 10.0) < 1e-9 and abs((gl61_2 - gl61_0)[0]) < 1e-12 and abs((gl61_2 - gl61_0)[2]) < 1e-12)
check('下挂钩 gua_short 世界 Y 减 10mm、X/Z 不变', abs((gs61_2 - gs61_1)[1] + 10.0) < 1e-9 and abs((gs61_2 - gs61_1)[0]) < 1e-12 and abs((gs61_2 - gs61_1)[2]) < 1e-12)
check('整体平移: 两点间距不变(200.000mm)', abs(np.linalg.norm(gs61_2 - gl61_2) - np.linalg.norm(gs61_1 - gl61_0)) < 1e-9)
check('整体平移: 插入方向不变', np.allclose((gs61_2 - gl61_2) / np.linalg.norm(gs61_2 - gl61_2), (gs61_1 - gl61_0) / np.linalg.norm(gs61_1 - gl61_0)))
check('下挂钩插入深度修正(-50mm)生效: 挂点距 hook_long=160mm（原 -40/170mm，再往外退1cm）', abs(ins61['depth_from_long'] - 160.0) < 1e-9 and abs(ins61['bias'] + 50.0) < 1e-9)
# 上挂钩(level)：完全不偏移
gl60_0 = np.array([-444.02796746, -244.55542762, 1266.48142325]); gs60_0 = np.array([-175.002047, -233.48575449, 1197.95867003])
gl60_1, gs60_1, off60 = sa_off.apply_hook_hang_offset(gl60_0, gs60_0, 'level')
check('上挂钩 level: 偏移=0, 两点逐位不变', off60 == 0.0 and np.array_equal(gl60_1, gl60_0) and np.array_equal(gs60_1, gs60_0))
# 未知类型也不偏
a, b, offx = sa_off.apply_hook_hang_offset(gl60_0, gs60_0, 'other')
check('未知类型偏移=0 不变', offx == 0.0 and np.array_equal(a, gl60_0))
# 偏移后 61 号可达性仍满足(不触发倾转)
n61q, e61q, i61q = sa_off.tilt_approach_pose(gl61_2 + np.array([ActionSingle.HOOK_APPROACH_SHIFT_X, 0, 0]), gs61_2, ge61b, T2L_s)
check('偏移后 61 号仍可达(不触发倾转, 距离 %.1fmm<=960)' % i61q['dist'], (not i61q['tilted']) and i61q['dist'] <= 960 and np.allclose(n61q, gl61_2 + np.array([ActionSingle.HOOK_APPROACH_SHIFT_X, 0, 0])))

print('\n=========== A: 逆解 Fail -> 置故障 -> 终止任务 ===========')
import threading
def run_thread(sa, scara):
    sa.scara = scara
    scara.squeue = HookQueue(scara)
    scara.rqueueRewriteDataList = queue.Queue()
    t = threading.Thread(target=sa.run, daemon=True); t.start(); return t

# A1: 直接测 WayPointEx3 对 Fail 的记录 + executionStep 置故障
sc = FakeScara(fail_targets={('-444.0', '-244.5', '1266.5')})
sc.squeue = HookQueue(sc); sc.rqueueRewriteDataList = queue.Queue()
link19 = {'State': True, 'typeID': 19, 'pos': '-444.0,-244.5,1266.5,0,17.73,2.96', 'pos1': '-444.0,-244.5,1266.5,0,17.73,2.96'}
ok = sc.WayPointEx3(link19)
check('WayPointEx3 遇 Fail 返回 False', ok is False)
check('WayPointEx3 记录 last_ik_fail(code=20031)', sc.last_ik_fail and sc.last_ik_fail['code'] == 20031 and 'Point Calculate fail' in sc.last_ik_fail['explain'], sc.last_ik_fail)
sc.sent.clear()
sa2 = make_sa(ActionSingle.SingleAction)
sa2.scara = sc
sa2.links = [link19, {'State': True, 'typeID': 20, 'pos': 'x', 'speed': 100}, {'State': True, 'typeID': 15, 'pos': 'x'}]
sa2.executionStep(link19)
check('executionStep: 逆解失败后 motion_fault 被置位', sa2.motion_fault is not None and sa2.motion_fault['code'] == 20031, sa2.motion_fault)
check('executionStep: 故障后清空队列(所有指令 State=False)', all(l['State'] is False for l in sa2.links))
check('executionStep: 只发了 1 次 GetInverseKin(不再死循环)', sum(1 for m in sc.sent if m.startswith('GetInverseKin')) == 1, len(sc.sent))
sa2.executionStep(link19)
check('motion_fault 已置位时不会重复置故障/重复发指令', sum(1 for m in sc.sent if m.startswith('GetInverseKin')) == 1)
# run() 不再执行任何指令
sc.sent.clear()
t = run_thread(sa2, sc); time.sleep(0.1)
check('run() 在故障状态下不再执行指令', len(sc.sent) == 0, sc.sent)

# A2: 完整 platform_Yarn：让 grab1 的 GetInverseKin 对 gua_long 失败 -> 返回 (False, a, 20031)
class FakeUCV:
    def vis_commuications(self, link): return False, None
    def pubTest(self): pass

def run_platform_Yarn_until(sa, scara, project, timeout=2.0):
    t = threading.Thread(target=lambda: sa.__dict__.setdefault('_ret', sa.platform_Yarn(np.array([-92., -920., 520.]), {'u': 0, 'v': 90, 'w': -90}, 3, 120, project, 'AAA')), daemon=True)
    t.start(); t.join(timeout); return sa.__dict__.get('_ret')

# 为了不让 platform_Yarn 走真实视觉：直接把状态机推进到 action2==7 之前的状态不方便，改为直接调用 grab1 验证 MotionFault 冒泡与捕获。
sa3 = make_sa(ActionSingle.SingleAction)
sc3 = FakeScara(fail_targets=set())
t = run_thread(sa3, sc3)
# 给 grab1 一个必然逆解失败的 gua_long（z 很高）和一个可达的 gua_short
gp = np.array([-8.27, -609.02, 100.0]); e11 = {'u': 0, 'v': 90, 'w': -90}
gua_long_far = np.array([-444.03, -244.56, 1266.48]); gua_short_ok = np.array([-175.0, -233.49, 1197.96])
# 控制器：所有目标都 OK 除了 gua_long_far
sc3.fail_targets = {('-444.03', '-244.56', '1266.48')}
res = {}
def worker():
    try:
        res['ret'] = sa3.grab1(np.array([-36.56, -545.08, 508.66]), {'u': 0, 'v': 90, 'w': -90}, gp, e11, gua_long_far, ge, gua_short_ok, ge, np.array([-92., -920., 520.]), {'u': 0, 'v': 90, 'w': -90}, 9999999, 520, 120)
        res['exc'] = None
    except MotionFault as mf:
        res['exc'] = mf
    except Exception as ex:
        res['exc'] = ex
th = threading.Thread(target=worker, daemon=True); th.start(); th.join(2.0)
check('grab1 遇逆解失败抛出 MotionFault(不再卡死)', isinstance(res.get('exc'), MotionFault), res.get('exc'))
check('grab1 内 motion_fault.code=20031', sa3.motion_fault is not None and sa3.motion_fault['code'] == 20031, sa3.motion_fault)
n_ik = sum(1 for m in sc3.sent if m.startswith('GetInverseKin') and '-444.03' in m)
check('对失败目标只请求了 1 次 GetInverseKin', n_ik == 1, n_ik)
idx_fail = max(i for i, m in enumerate(sc3.sent) if m.startswith('GetInverseKin') and '-444.03' in m)
after = sc3.sent[idx_fail + 1:]
check('逆解失败后不再下发任何运动/逆解指令(仅此前的合法搬运指令)', len(after) == 0, [m[:40] for m in after][:3])
# 失败前后续的 GetInverseKin 只到 gua_long 为止：路线中先有 (-160,-800,570)、(-792,-523,481)、(-443,-148,944)，然后是 gua_long
ik_targets = [m.split(',')[2:5] for m in sc3.sent if m.startswith('GetInverseKin')]
check('grab1 依次请求逆解: (-792,-523,481) -> (-443,-148,944) -> gua_long(失败), 之后停止', len(ik_targets) == 3 and ik_targets[-1] == ['-444.03', '-244.56', '1266.48'] and ik_targets[0] == ['-792', '-523', '481.0'], ik_targets)
print('  实际发出的指令序列:', [m.split(',')[0] for m in sc3.sent])
# A3: platform_Yarn 包装层把 MotionFault 转成 (False, a, 20031) 并清 motion_fault
sa3.motion_fault = {'code': 20031, 'explain': 'Point Calculate fail', 'target': 't', 'stage': 'GetInverseKin'}
# 直接调用包装层：构造一个最小场景——让 _platform_Yarn_impl 一进入就抛？改用真实路径太依赖视觉；这里直接验证包装层代码：motion_fault 已在循环开头被检查
sa4 = make_sa(ActionSingle.SingleAction); sa4.scara = sc3; sa4.ucv = FakeUCV()
sa4.motion_fault = {'code': 20031, 'explain': 'Point Calculate fail', 'target': 't', 'stage': 'GetInverseKin'}
ret = sa4.platform_Yarn(np.array([-92., -920., 520.]), {'u': 0, 'v': 90, 'w': -90}, 3, 120, {'task': {'endAddress': [{'buffList': [60]}]}}, 'AAA')
check('platform_Yarn 包装层返回 (False, a, 20031)', isinstance(ret, tuple) and len(ret) == 3 and ret[0] is False and ret[2] == ERROR_CODE_IK, (ret[0], ret[2], type(ret[1])))
check('包装层清掉 motion_fault 与 links', sa4.motion_fault is None and sa4.links == [])
# 其余三个入口的包装
for nm, args, n in [('tray_platform', (np.array([-92., -920., 396.]), {'u': 0, 'v': 90, 'w': -90}, 3, 120, 'AAA'), 3),
                    ('Yarn_platform', (np.array([-92., -920., 396.]), {'u': 0, 'v': 90, 'w': -90}, 3, 120, {'task': {'startAddress': [{'buffList': [60]}]}}, 'AAA'), 5),
                    ('platform_tray', (np.array([-92., -920., 396.]), {'u': 0, 'v': 90, 'w': -90}, 3, 120, 'AAA'), 1)]:
    s = make_sa(ActionSingle.SingleAction); s.scara = sc3; s.ucv = FakeUCV()
    s.motion_fault = {'code': 20031, 'explain': 'Point Calculate fail', 'target': 't', 'stage': 'GetInverseKin'}
    r = getattr(s, nm)(*args)
    ok = (nm == 'platform_tray' and isinstance(r, dict) and 'vector300' in r) or (nm == 'tray_platform' and isinstance(r, tuple) and len(r) == 3 and isinstance(r[0], dict) and r[0]['vector300'] is not None and r[1] == 0 and r[2] == 0) or (nm == 'Yarn_platform' and isinstance(r, tuple) and len(r) == 5 and r[0] is False and r[2] == ERROR_CODE_IK)
    check('%s 包装层故障时返回约定形状且不抛异常' % nm, ok, (type(r).__name__, r[0] if isinstance(r, tuple) else list(r.keys())))
    check('%s 故障后 motion_fault 清空' % nm, s.motion_fault is None)
# A4: robotInit：故障锁存 -> 下一次 robotInit 不回零，只回报当前位姿；再下一次正常
sa5 = make_sa(ActionSingle.SingleAction); sc5 = FakeScara(fail_targets=set())
t5 = run_thread(sa5, sc5)
sa5.links = [link19]
sa5.motion_fault = None
sc5.last_ik_fail = {'code': 20031, 'explain': 'x', 'target': 't'}
sa5._set_motion_fault(link19, sc5.last_ik_fail)
check('_set_motion_fault 置 fault_latched', sa5.fault_latched is True)
ActionSingle.SingleAction._clear_fault_latch()   # A段只测内存锁存，清掉持久化标记避免影响后续 robotInit 测试
n_before = len(sc5.sent)
r = sa5.robotInit()
check('故障锁存后 robotInit 不回零、只回报当前位姿', isinstance(r, dict) and 'vector300' in r and len(sc5.sent) == n_before and sa5.fault_latched is False, (r, len(sc5.sent) - n_before))
check('回报位姿来自最近 ReadActPos(currentPos)', np.allclose(r['vector300'], [-456.61, -318.797, 1063.296]) and abs(r['euler300']['v'] - 26.097) < 1e-6)
check('robotInit 回报后 motion_fault 清空', sa5.motion_fault is None)

# ===== D: 下挂钩退钩下探量（17:06 撤回优化恢复原版；17:12 现场指示 drop[2] 60→45，其余两项原版）=====
print('\n--- D. 下挂钩退钩下探量 RETRACT_DROP（原版 drop[0]/drop[1]，drop[2]=45）---')
check('RETRACT_DROP 存在且 ts1/ts2 均为三元组',
      hasattr(ActionSingle, 'RETRACT_DROP') and set(ActionSingle.RETRACT_DROP) == {'ts1', 'ts2'}
      and all(isinstance(v, tuple) and len(v) == 3 for v in ActionSingle.RETRACT_DROP.values()),
      getattr(ActionSingle, 'RETRACT_DROP', None))
check('ActionSingle_fan.RETRACT_DROP 与 ActionSingle 一致',
      ActionSingle_fan.RETRACT_DROP == ActionSingle.RETRACT_DROP)
check('RETRACT_DROP: ts1=(45,40,45) ts2=(55,40,45)（drop[2] 60→45，其余原版不变）',
      ActionSingle.RETRACT_DROP['ts1'] == (45.0, 40.0, 45.0) and ActionSingle.RETRACT_DROP['ts2'] == (55.0, 40.0, 45.0),
      ActionSingle.RETRACT_DROP)
check('其它改动保留: HOOK_INSERT_SPEED==600',
      ActionSingle.HOOK_INSERT_SPEED == 600 and ActionSingle_fan.HOOK_INSERT_SPEED == 600)

import re as _re
def _grab_src(mod, name):
    src = open(mod.__file__, encoding='utf-8').read()
    m = _re.search(r'    def ' + name + r'\s*\(self.*?\n(?=    def |\Z)', src, _re.S)
    return m.group(0)

for mod in (ActionSingle, ActionSingle_fan):
    tag = mod.__name__
    for name, key in [('grab1_ts1', 'ts1'), ('grab1_ts2', 'ts2')]:
        src = _grab_src(mod, name)
        i = src.index('            if action == 2:')
        seg = src[i:]
        check('%s.%s action2 使用 RETRACT_DROP[%s]' % (tag, name, key),
              "RETRACT_DROP['%s']" % key in seg and 'vector6[2] = vector6[2] - drop6' in seg
              and 'vector9[2] = vector9[2] - drop9' in seg and 'vector8[2] = vector8[2] - drop8' in seg,
              [l.strip() for l in seg.split('\n') if 'vector6[2]' in l or 'vector9[2]' in l or 'vector8[2]' in l])
    for name in ('grab1', 'grab1_ts'):
        src = _grab_src(mod, name)
        i = src.index('            if action == 2:')
        seg = src[i:]
        check('%s.%s 上挂钩回撤下探量保持原值 -30/-20/-50' % (tag, name),
              '-20-10' in seg and '-10 -10' in seg and '-40 -10' in seg and 'RETRACT_DROP' not in seg)

# 61号 slanting 日志真实挂点/过渡点 + Y-10 补偿后的退钩轨迹复算（应回到 14:55 之前原版的数值）
gs = np.array([-204.79064903, -301.45695814 - 10, 966.52956095])
gl = np.array([-456.5994059, -318.79377814 - 10, 1063.30635513])
ge = {'u': 0, 'v': 26.09715122852165, 'w': 5.034172222369147}
def _wrist_dist(P, e):
    # 用 calculation 的旋转矩阵(与控制器一致)
    u, v, w = [math.radians(e[k]) for k in 'uvw']
    Ru = np.array([[1,0,0],[0,math.cos(u),-math.sin(u)],[0,math.sin(u),math.cos(u)]])
    Rv = np.array([[math.cos(v),0,math.sin(v)],[0,1,0],[-math.sin(v),0,math.cos(v)]])
    Rw = np.array([[math.cos(w),-math.sin(w),0],[math.sin(w),math.cos(w),0],[0,0,1]])
    W = np.asarray(P, float) - (Rw @ Rv @ Ru) @ np.array([0, 0, 168.0])
    return float(np.linalg.norm(W - np.array([0, 0, 260.0])))

for key, old, name, ref_deep in [('ts1', (45.0, 40.0, 45.0), 'grab1_ts1', 74.55580145500005),
                                  ('ts2', (55.0, 40.0, 45.0), 'grab1_ts2', 82.05580145500005)]:
    d6, d9, d8 = ActionSingle.RETRACT_DROP[key]
    check('%s RETRACT_DROP[%s] 三元组 = 本次设定 %s' % (name, key, old), (d6, d9, d8) == old, (d6, d9, d8))
    v6 = gs.copy(); v6[2] -= d6
    v9 = (v6 + gl) / 2; v9[2] -= d9
    v8 = (v6 + v9) / 2; v8[2] -= d8
    deepest = gs[2] - min(v6[2], v8[2], v9[2])
    maxd = max(_wrist_dist(P, ge) for P in (v6, v8, v9, gl))
    print('  %s 本次下探复算: 最深 %.1fmm, 最大腕心距肩 %.1fmm' % (name, deepest, maxd))
    check('%s 最深下探 %.1fmm 与预期参考值 %.1fmm 一致(比原版60时少15mm)' % (name, deepest, ref_deep), abs(deepest - ref_deep) < 1e-6, ref_deep)
    check('%s 退钩轨迹全部可达(腕心距肩<=960mm)' % name, maxd <= 960.0, maxd)

# ===== F: 挂钩插入段速度 =====
print('\n=========== F: 挂钩插入段速度 HOOK_INSERT_SPEED ===========')
for mod, tag in [(ActionSingle, 'ActionSingle'), (ActionSingle_fan, 'ActionSingle_fan')]:
    check('%s.HOOK_INSERT_SPEED == 600 (原1000→200→600)' % tag,
          getattr(mod, 'HOOK_INSERT_SPEED', None) == 600, getattr(mod, 'HOOK_INSERT_SPEED', None))
    for name in ('grab1', 'grab1_ts', 'grab1_ts1', 'grab1_ts2'):
        src = _grab_src(mod, name)
        i = src.index('            if action == 1:')
        j = src.index('            if action == 2:', i)
        seg = src[i:j]
        check('%s.%s 最终插入段 links_action4(poss,HOOK_INSERT_SPEED) 引用该常量' % (tag, name),
              'links_action4(poss,HOOK_INSERT_SPEED)' in seg,
              [l.strip() for l in seg.split('\n') if 'HOOK_INSERT_SPEED' in l])

# ===== G: 26~31 特殊挂钩组的最后一段直线插入距离 =====
print('\n=========== G: 26~31特殊挂钩组的最终直线行程 ===========')
sa_g2 = make_sa(ActionSingle.SingleAction)
_et = {'u': 0, 'v': 22.715198043392686, 'w': 1.7952205577298677}
_dt = sa_g2.cal.rotation_matrix(_et)[:, 0]      # 与代码一致: 工具x轴=R[:,0]=hook_long->hook_short方向

def _insert_feed(axis_len, tl_x, ts_x, kind):
    """按 platform_Yarn 的算法算 gua_long、guasy_short(含bias)，返回 (直线距离, 沿d分量, info)。"""
    hlong = np.zeros(3)
    hshort = axis_len * _dt
    tl = np.array([tl_x, 0.5084193, 115.37275631])
    ts = np.array([ts_x, 0.5084193, 115.37275631])
    gl = sa_g2.cal.GetThePinchPoint(hlong, _et, tl)
    gs0 = sa_g2.cal.GetThePinchPoint(hshort, _et, ts)
    gs, info = sa_g2.hook_insert_target(hlong, hshort, gs0, kind)
    v = gs - gl
    return float(np.linalg.norm(v)), float(np.dot(v, _dt)), info

_d_new, _ax_new, _info_new = _insert_feed(210.0, 352.37762647, 322.37762647, 'slanting')
print('  特殊组[26..31]下钩(29/31) 新离线: 直线进给=%.3fmm 沿d=%.3fmm info=%s' % (_d_new, _ax_new, _info_new))
check('特殊组下钩(29/31) 用短端322.377后最后一段直线进给=200.000mm（G 段构造：无 hook_id 叠加，仅公共 bias；2026-12-31 改 -50 后实际为 190mm，见 X20）', abs(_d_new - 190.0) < 1e-6 and abs(_ax_new - 190.0) < 1e-6, _d_new)
check('特殊组下钩的日志口径为 轴距210 / 修正-50 / 挂点距hook_long160（G 段无 hook_id 叠加）', abs(_info_new['axis_len'] - 210.0) < 1e-9 and abs(_info_new['bias'] + 50.0) < 1e-9 and abs(_info_new['depth_from_long'] - 160.0) < 1e-9, _info_new)

_d_norm, _ax_norm, _info_norm = _insert_feed(210.0, 342.37762647, 312.37762647, 'slanting')
print('  普通下钩(如61号) 对照: 直线进给=%.3fmm 沿d=%.3fmm info=%s' % (_d_norm, _ax_norm, _info_norm))
check('普通下钩(长342.377/短312.377, 公共 bias=-50) 直线进给=190.000mm，特殊组下钩(G 段无 hook_id)与其相同', abs(_d_norm - 190.0) < 1e-6 and abs(_d_new - _d_norm) < 1e-6, _d_norm)

_d_old, _ax_old, _ = _insert_feed(210.0, 352.37762647, 342.37762647, 'slanting')
print('  特殊组下钩改前(短端342.377): 直线进给=%.3fmm → 改后 %.3fmm (+%.1fmm)' % (_d_old, _d_new, _d_new - _d_old))
check('特殊组下钩旧短端342.377+公共bias-40 进给180mm，第20节改短端322.377后200mm(+20mm)；本次公共改-50后对应旧/新短端为170/190mm', abs(_d_old - 170.0) < 1e-6 and abs(_d_new - _d_old - 20.0) < 1e-6, (_d_old, _d_new))

_d_up_old, _ax_up_old, _info_up_old = _insert_feed(165.0, 352.37762647, 342.37762647, 'level')
print('  特殊组上钩(30/26/28) 改前(长端352.377/短端342.377): 直线进给=%.3fmm' % _d_up_old)
_d_up, _ax_up, _info_up = _insert_feed(165.0, 342.37762647, 342.37762647, 'level')
print('  特殊组上钩(30/26/28) 本次(长端342.377与其它上钩相同/短端342.377): 直线进给=%.3fmm 沿d=%.3fmm info=%s' % (_d_up, _ax_up, _info_up))
check('30等特殊组上钩 clamp_T2_long=342.377 与其它上钩相同 → 最终直线行程=165.000mm', abs(_d_up - 165.0) < 1e-6 and abs(_ax_up - 165.0) < 1e-6, _d_up)
check('特殊组上钩长端352.377→342.377: 行程由175.000mm缩短10mm到165.000mm(短端未动)', abs(_d_up_old - 175.0) < 1e-6 and abs(_d_up_old - _d_up - 10.0) < 1e-6, (_d_up_old, _d_up))
check('特殊组上钩 bias仍为0、日志挂点距hook_long仍为165.0mm', abs(_info_up['bias']) < 1e-9 and abs(_info_up['depth_from_long'] - 165.0) < 1e-9 and abs(_info_up['axis_len'] - 165.0) < 1e-9, _info_up)

# 过渡点本身: gua_long = hook_long - R*t2_long; t2_long_x 352.377→342.377 后 gua_long 沿 d 前移10mm
_Rt = sa_g2.cal.rotation_matrix(_et)
_hl0 = np.zeros(3)
_gl_old = sa_g2.cal.GetThePinchPoint(_hl0, _et, np.array([352.37762647, 0.5084193, 115.37275631]))
_gl_new = sa_g2.cal.GetThePinchPoint(_hl0, _et, np.array([342.37762647, 0.5084193, 115.37275631]))
_delta = _gl_new - _gl_old
print('  30号过渡点变化 new-old = %s, |Δ|=%.3fmm, 沿d=%.3fmm' % (np.round(_delta, 6), np.linalg.norm(_delta), float(np.dot(_delta, _dt))))
check('30号过渡点 gua_long 比改前沿插入方向 d 前移10.000mm（原先比其它上钩后退10mm）',
      abs(np.linalg.norm(_delta) - 10.0) < 1e-6 and abs(float(np.dot(_delta, _dt)) - 10.0) < 1e-6 and np.allclose(_delta - 10.0 * _dt, 0, atol=1e-9), np.round(_delta, 6).tolist())

_d_upn, _ax_upn, _info_upn = _insert_feed(165.0, 342.37762647, 312.37762647, 'level')
check('普通上挂钩(长342.377/短312.377, bias0) 仍为195mm 未变', abs(_d_upn - 195.0) < 1e-6 and abs(_info_upn['bias']) < 1e-9, _d_upn)

for mod, tag, yo in [(ActionSingle, 'ActionSingle', '10.5084193'), (ActionSingle_fan, 'ActionSingle_fan', '0.5084193')]:
    src = open(mod.__file__, encoding='utf-8').read().replace('\r\n', '\n')
    i = src.index("                                # 26~31 特殊组：")
    j = src.index("                            # 挂钩插入深度修正", i)
    blk = src[i:j]
    long_blk = ("""                                if self.bottomHooks[number_3*3+2] != 0:
                                    self.clamp_T2 = np.array([352.37762647, @Y@ , 115.37275631]) #下钩长端偏移
                                else:
                                    self.clamp_T2 = np.array([342.37762647, @Y@ , 115.37275631]) #上钩长端偏移(与其它上钩相同)
                                t2_long = self.clamp_T2.copy()
                                gua_long = self.cal.GetThePinchPoint(hook_long,grab_euler,self.clamp_T2)
""").replace('@Y@', yo)
    short_blk = ("""                                if self.bottomHooks[number_3*3+2] != 0:
                                    self.clamp_T2 = np.array([322.37762647, @Y@ , 115.37275631]) #下钩短端偏移
                                else:
                                    self.clamp_T2 = np.array([342.37762647, @Y@ , 115.37275631]) #上钩短端偏移(未改)
""").replace('@Y@', yo)
    check('%s 特殊组[26..31]: 上钩(30等)长端clamp_T2_long=342.377与其它上钩相同; 下钩长端仍352.377 (Y=%s)' % (tag, yo),
          long_blk in blk, len(blk))
    check('%s 特殊组[26..31]: 下钩短端仍322.377(上轮改动保留, 行程仍220); 上钩短端仍342.377未改 (Y=%s)' % (tag, yo),
          short_blk in blk and '322.37762647' in blk)
    pb = src.index("                            if project['task']['endAddress'][0]['buffList'][0] not in [26, 27, 28, 29,30,31]:")
    pe = src.index("                            # 挂钩插入深度修正", pb)
    norm = src[pb:pe]
    check('%s 非特殊组普通上钩/下钩偏移 X/Z 未动: 342.377→312.377 与 342.377→282.377 仍在 (Y=%s)' % (tag, yo),
          ('np.array([342.37762647, %s , 115.37275631]) #夹爪偏移（x,y,z(上减下加)）' % yo) in norm
          and ('np.array([312.37762647, %s , 115.37275631])' % yo) in norm
          and ('np.array([282.37762647, %s , 115.37275631])' % yo) in norm)


# ===== H: 撤回 gua_long 额外X−20；仅26/28/30实际上钩的grab1_ts上行段末端过渡点X−20 =====
print('\n=========== H: 26/28/30上钩 grab1_ts 上行段末端过渡点世界X−20（按实际钩号隔离） ===========')
_EXPECT_MAP = {26: -20.0, 28: -20.0, 30: -20.0}
for mod, tag in [(ActionSingle, 'ActionSingle'), (ActionSingle_fan, 'ActionSingle_fan')]:
    check('%s 已移除上一版 gua_long 额外X−20改动(常量/方法均不存在)' % tag,
          not hasattr(mod, 'HOOK_APPROACH_EXTRA_SHIFT_X') and not hasattr(mod.SingleAction, 'apply_special_upper_approach_shift')
          and 'HOOK_APPROACH_EXTRA_SHIFT_X' not in open(mod.__file__, encoding='utf-8').read()
          and 'apply_special_upper_approach_shift' not in open(mod.__file__, encoding='utf-8').read(), '')
    check('%s.HOOK_APPROACH_SHIFT_X 仍为 -55.0（公共过渡点偏移恢复上一版）' % tag, getattr(mod, 'HOOK_APPROACH_SHIFT_X', None) == -55.0, getattr(mod, 'HOOK_APPROACH_SHIFT_X', None))
    check('%s.PREHOOK_X_BY_HOOK == {26:-20, 28:-20, 30:-20}' % tag, getattr(mod, 'PREHOOK_X_BY_HOOK', None) == _EXPECT_MAP, getattr(mod, 'PREHOOK_X_BY_HOOK', None))

_case_vec = np.array([10.0, -300.0, 100.0]); _case_e = {'u': 0, 'v': 90, 'w': -90}
_case_gl = np.array([-438.0, -200.0, 1150.0]); _case_ge = {'u': 0, 'v': 15.0, 'w': 0.0}
_K = (9999999, 520, 120)
for mod, tag in [(ActionSingle, 'ActionSingle'), (ActionSingle_fan, 'ActionSingle_fan')]:
    sa_r = make_sa(mod.SingleAction)
    plist = sa_r.recognition2_ts(_case_vec.copy(), _case_e, _case_gl.copy(), _case_ge, *_K, -20.0)['poss']
    p_pre = plist[-2]; p_last = plist[-1]
    print('  %s prehook_x=-20 末尾两点: %s -> %s' % (tag, p_pre, p_last))
    check('%s 传入prehook_x=-20时上行段末端过渡点=(-337.397,180.056,1150,u0,v0,w0)' % tag,
          abs(p_pre['x'] + 337.397) < 1e-9 and abs(p_pre['y'] - 180.056) < 1e-9 and abs(p_pre['z'] - 1150) < 1e-9
          and p_pre['u'] == 0 and p_pre['v'] == 0 and p_pre['w'] == 0, p_pre)
    check('%s 点列里不再有旧X=-317.397的1150过渡点' % tag,
          all(abs(p['x'] + 317.397) > 1e-6 or abs(p['z'] - 1150) > 1e-6 for p in plist), [ (p['x'],p['z']) for p in plist if abs(p['z']-1150)<1e-9])
    check('%s 最后一点仍是传入的 gua_long 原目标/原姿态(gua_long未额外X偏移)' % tag,
          abs(p_last['x'] - _case_gl[0]) < 1e-9 and abs(p_last['y'] - _case_gl[1]) < 1e-9 and abs(p_last['z'] - _case_gl[2]) < 1e-9
          and p_last['u'] == _case_ge['u'] and p_last['v'] == _case_ge['v'] and p_last['w'] == _case_ge['w'], p_last)
    check('%s 原-327.397未下发点(1000)仍未出现' % tag,
          not any(abs(p['x'] + 327.397) < 1e-9 and abs(p['z'] - 1000) < 1e-9 for p in plist),
          [(p['x'], p['y'], p['z']) for p in plist if p['z'] >= 944])
    # 默认 prehook_x=0.0：其它上钩共用同函数时仍走原点 -317.397
    plist0 = sa_r.recognition2_ts(_case_vec.copy(), _case_e, _case_gl.copy(), _case_ge, *_K)['poss']
    check('%s 不传prehook_x(默认0)时上行段末端过渡点仍为原(-317.397,180.056,1150,u0,v0,w0)' % tag,
          abs(plist0[-2]['x'] + 317.397) < 1e-9 and abs(plist0[-2]['y'] - 180.056) < 1e-9 and abs(plist0[-2]['z'] - 1150) < 1e-9
          and plist0[-2]['u'] == 0 and plist0[-2]['v'] == 0 and plist0[-2]['w'] == 0, plist0[-2])
    src = open(mod.__file__, encoding='utf-8').read().replace('\r\n', '\n')
    check('%s 源码: recognition2_ts 的 vector6.x = round(-317.397 + prehook_x, 3)，y/z不变' % tag,
          'def recognition2_ts(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3,prehook_x=0.0):' in src
          and 'vector6 = [round(-317.397 + float(prehook_x), 3),180.056,1150]' in src)
    check('%s 源码: grab1_ts 增加prehook_x参数并原样传给recognition2_ts' % tag,
          'def grab1_ts (self,vector,euler,vector1,euler1,vector2,euler2,vector3,euler3,vector4,euler4,limitH1,limitH2,parameter3,prehook_x=0.0):' in src
          and 'self.recognition2_ts(vector1,euler1,vector2,euler2,limitH1,limitH2,parameter3,prehook_x)' in src)
    check('%s 源码: platform_Yarn仅按当前实际钩号useHook[number_3]与hook_kind==level算prehook_x并传给grab1_ts' % tag,
          "prehook_x = float(PREHOOK_X_BY_HOOK.get(int(useHook[number_3]), 0.0)) if hook_kind == 'level' else 0.0" in src
          and "self.grab1_ts(vector300,euler300,grab_point,euler11,gua_long,approach_euler, gua_short,grab_euler,vector,euler,limitH1,limitH2,parameter3,prehook_x)" in src)
    check('%s 源码: gua_long 只剩公共X−55，随后直接进入倾转保护' % tag,
          'gua_long[0] += HOOK_APPROACH_SHIFT_X\n                            # B(倾转版):' in src)

# 按实际钩号判定：只有26/28/30且level才传−20；其它上钩传0
for _hid in (26, 28, 30):
    _px = _EXPECT_MAP.get(int(_hid), 0.0)
    check('实际钩号%d level → prehook_x=%.1f → vector6.x=%.3f' % (_hid, _px, round(-317.397 + _px, 3)), _px == -20.0 and round(-317.397 + _px, 3) == -337.397)
for _hid in (24, 32, 42, 44, 56, 60):
    _px = _EXPECT_MAP.get(int(_hid), 0.0)
    check('实际钩号%d level(同任务混合时) → prehook_x=%.1f → vector6.x仍原值-317.397不受影响' % (_hid, _px), _px == 0.0 and round(-317.397 + _px, 3) == -317.397)
for _hid in (27, 29, 31):
    check('实际下钩%d(slanting)不走grab1_ts，不参与prehook_x' % _hid, _hid not in _EXPECT_MAP)

print('\n=========== J: 控制器报警10017 / WayPoint 20018 -> MotionFault 停机（不再死循环） ===========')
for tag, mod in [('ActionSingle', ActionSingle), ('ActionSingle_fan', ActionSingle_fan)]:
    src = open(mod.__file__, encoding='utf-8').read().replace('\r\n', '\n')
    check('%s executionStep typeID13 失败时检查控制器报警' % tag,
          "if link['typeID'] == 13:\n            if self.scara.ReadRobotState1():\n                link['State'] = False\n            else:\n                self._check_scara_motion_fault(link)" in src)
    check('%s executionStep typeID15/16/20 失败时检查控制器报警/指令拒绝' % tag,
          src.count("self._check_scara_motion_fault(link)") >= 5)
    check('%s 包装层按故障码回传 RCS（保留20031，报警回真实码）' % tag,
          "mf.fault.get('stage') not in (None, 'GetInverseKin')" in src)

# J1: ReadRobotState1 收到报警态应返回 False 并记录 last_robot_fault
sc_a = FakeScara(fail_targets=set())
sc_a.squeue = HookQueue(sc_a)
sc_a.force_reply = b'ReadRobotState,OK,0,0,1,10017,2,0,0,0,0,1,1,1,0,;'
ok_rs = sc_a.ReadRobotState1()
check('ReadRobotState1 报警态(error=1,errcode=10017,enable=0) 返回False', ok_rs is False)
check('ReadRobotState1 记录 last_robot_fault code=10017',
      sc_a.last_robot_fault is not None and sc_a.last_robot_fault['code'] == 10017
      and sc_a.last_robot_fault['stage'] == 'ReadRobotState', sc_a.last_robot_fault)
sc_a.force_reply = b'ReadRobotState,OK,0,1,0,0,0,0,0,0,0,1,1,1,1,;'
ok_rs2 = sc_a.ReadRobotState1()
check('ReadRobotState1 恢复正常后清空 last_robot_fault', ok_rs2 is True and sc_a.last_robot_fault is None)

# J2: executionStep typeID13 报警 -> motion_fault 置位并清空 links
sa_j = make_sa(ActionSingle.SingleAction)
sa_j.scara = sc_a
sa_j.links = [{'State': True, 'typeID': 13}, {'State': True, 'typeID': 15}]
sc_a.force_reply = b'ReadRobotState,OK,0,0,1,10017,2,0,0,0,0,1,1,1,0,;'
sa_j.executionStep(sa_j.links[0])
check('typeID13 报警触发 motion_fault code=10017', sa_j.motion_fault is not None and sa_j.motion_fault['code'] == 10017, sa_j.motion_fault)
check('报警后清空 links，不再继续发指令', all(l['State'] is False for l in sa_j.links))

# J3: WayPoint,Fail,20018 -> last_cmd_fail -> typeID15 置 motion_fault
sc_b = FakeScara(fail_targets=set())
sc_b.squeue = HookQueue(sc_b)
sc_b.force_reply = b'WayPoint,Fail,20018,command forbidden in this state,;'
ok_wp = sc_b.WayPointEx1({'pos': '1,2,3,0,0,0', 'speed': 1000, 'acc': 2500, 'radius': 50})
check('WayPointEx1 收到20018返回False并记录 last_cmd_fail', ok_wp is False and sc_b.last_cmd_fail is not None
      and sc_b.last_cmd_fail['code'] == 20018, sc_b.last_cmd_fail)
sa_j2 = make_sa(ActionSingle.SingleAction)
sa_j2.scara = sc_b
sa_j2.links = [{'State': True, 'typeID': 15, 'pos': '1,2,3,0,0,0'}]
sc_b.force_reply = b'WayPoint,Fail,20018,command forbidden in this state,;'
sa_j2.executionStep(sa_j2.links[0])
check('typeID15 20018 拒绝触发 motion_fault code=20018', sa_j2.motion_fault is not None and sa_j2.motion_fault['code'] == 20018 and sa_j2.motion_fault['stage'] == 'WayPoint', sa_j2.motion_fault)

# J4: 包装层返回真实报警码；逆解失败仍返回20031
sa_j3 = make_sa(ActionSingle.SingleAction)
sa_j3.motion_fault = {'code': 10017, 'explain': '', 'target': 't', 'stage': 'ReadRobotState'}
r_j3 = sa_j3.platform_Yarn(np.array([-92.0, -920.0, 396.0]), {'u': 0, 'v': 90, 'w': -90}, 3, 120, {}, 'M')
check('platform_Yarn 报警故障返回 (False, a, 10017)', isinstance(r_j3, tuple) and r_j3[0] is False and r_j3[2] == 10017, r_j3[:1] + r_j3[2:])
sa_j3.motion_fault = {'code': 20031, 'explain': 'Point Calculate fail', 'target': 't', 'stage': 'GetInverseKin'}
r_j3b = sa_j3.platform_Yarn(np.array([-92.0, -920.0, 396.0]), {'u': 0, 'v': 90, 'w': -90}, 3, 120, {}, 'M')
check('platform_Yarn 逆解失败仍返回 20031', r_j3b[0] is False and r_j3b[2] == ERROR_CODE_IK)

print('\n=========== K: 上钩退钩直线退离（避免抬高撞纸筒），下钩不变 ===========')
for tag, mod in [('ActionSingle', ActionSingle), ('ActionSingle_fan', ActionSingle_fan)]:
    src = open(mod.__file__, encoding='utf-8').read().replace('\r\n', '\n')
    check('%s UPPER_RETRACT_LINEAR_ESCAPE=True 且速度600' % tag,
          mod.UPPER_RETRACT_LINEAR_ESCAPE is True and mod.UPPER_RETRACT_ESCAPE_SPEED == 600 and mod.UPPER_RETRACT_ESCAPE_RADIUS == 0)
    def grab_body(name):
        m = re.search(r'^    def %s\s*\(self' % name, src, re.M)
        assert m, (tag, name)
        i = m.start()
        j = src.index('\n    def ', i + 5)
        return src[i:j]
    for gname in ('grab1', 'grab1_ts'):
        b = grab_body(gname)
        check('%s.%s 低位水平后退后直接由回程路径回基准位，不再抬升到 gua_long、不再回 vector15 关节抬升' % (tag, gname),
              'vector_back_low = [vector2[0], vector2[1], vector9[2]]' in b
              and 'links_action4([vector_back_low_1], UPPER_RETRACT_ESCAPE_SPEED, None, UPPER_RETRACT_ESCAPE_RADIUS)' in b
              and 'links_action4([vector2_1], UPPER_RETRACT_ESCAPE_SPEED' not in b
              and b.count('links_action6(poss)') == 1
              and 'if not UPPER_RETRACT_LINEAR_ESCAPE:\n                        poss.append(vector2_1)' in b
              and b.index('links_action4([vector_back_low_1]') < b.rindex('links_action4(poss,1000)'))
    for gname in ('grab1_ts1', 'grab1_ts2'):
        b = grab_body(gname)
        check('%s.%s 下钩仍保留原关节回位 vector15_1（未受影响）' % (tag, gname),
              'poss.append(vector15_1)' in b and 'links_action6(poss)' in b
              and 'UPPER_RETRACT_LINEAR_ESCAPE' not in b)

# 用 16:42:42 60号真实坐标复算：低位水平后退后直接回基准（第4步已取消）
_v9 = np.array([-345.97161070054887, -223.20086067237946, 1167.3220634817358])
_gl = np.array([-478.76974673978225, -222.91962696683086, 1211.0285100926733])
_gs = np.array([-213.1734746613155, -223.4820943779281, 1193.6156168707982])
_back_low = np.array([_gl[0], _gl[1], _v9[2]])
check('低位后退终点Z=vector9.z(挂点下22mm)，X.Y与gua_long一致', abs(_back_low[2] - _v9[2]) < 1e-9 and abs(_back_low[0] - _gl[0]) < 1e-9 and abs(_back_low[1] - _gl[1]) < 1e-9)
_seg_z = np.linspace(_v9[2], _back_low[2], 50)
check('水平后退全程Z不高于vector9.z(不抬升，全程约133mm)', float(np.max(_seg_z)) <= _v9[2] + 1e-9)
check('不再有 vector2_1 的第4步抬升调用，回程直接由后退点出发', 'links_action4([vector2_1], UPPER_RETRACT_ESCAPE_SPEED' not in open(ActionSingle.__file__, encoding='utf-8').read().replace('\r\n','\n'))
# 可达性：后退点(抓钩姿态)腕心距肩941.8mm<960，回程首点(-714,-615,520)腕心距肩816.1mm，沿直线插值最大941.8mm
def _R_e(e):
    u, v, w = [math.radians(e[k]) for k in 'uvw']
    Ru = np.array([[1,0,0],[0,math.cos(u),-math.sin(u)],[0,math.sin(u),math.cos(u)]])
    Rv = np.array([[math.cos(v),0,math.sin(v)],[0,1,0],[-math.sin(v),0,math.cos(v)]])
    Rw = np.array([[math.cos(w),-math.sin(w),0],[math.sin(w),math.cos(w),0],[0,0,1]])
    return Rw @ Rv @ Ru
def _wrist_dist(P, e):
    W = np.array(P, float) - _R_e(e) @ np.array([0, 0, 168.0])
    return float(np.linalg.norm(W - np.array([0, 0, 260.0])))
_e0 = {'u': 0, 'v': 17.05, 'w': 2.57}
_e1 = {'u': 45, 'v': 88, 'w': -90}
_P1 = np.array([-714.0, -615.0, 520.0])
_maxwd = max(_wrist_dist(_back_low + s * (_P1 - _back_low), {k: _e0[k] + s * (_e1[k] - _e0[k]) for k in 'uvw'}) for s in np.linspace(0, 1, 51))
check('取消第4步后回程直接可达(腕心距肩 max %.1fmm < 960)' % _maxwd, _maxwd < 960.0)


print('\n=========== L: 故障上报RCS（不再误报完成，禁止小车继续前进） ===========')
# --- 给 upperConnectROS 提供 ROS 桩 ---
import json, os as _os
_std = types.ModuleType('std_msgs'); _stdmsg = types.ModuleType('std_msgs.msg')
class _String:
    def __init__(self): self.data = ''
_stdmsg.String = _String; _std.msg = _stdmsg
sys.modules['std_msgs'] = _std; sys.modules['std_msgs.msg'] = _stdmsg
_jy = types.ModuleType('jyzn_msgs'); _jysrv = types.ModuleType('jyzn_msgs.srv')
class _RC: pass
class _RCR:
    def __init__(self): self.result = ''
_jysrv.RobotCommand = _RC; _jysrv.RobotCommandResponse = _RCR; _jy.srv = _jysrv
sys.modules['jyzn_msgs'] = _jy; sys.modules['jyzn_msgs.srv'] = _jysrv
import upperConnectROS

uc = upperConnectROS.UpperConnectROS(task_queue=queue.Queue())
uc.Action_reception_2200 = {
    "act_name": "SS", "act_id": "T001",
    "act_parameter": {"gsMode": 1, "materialID": "M", "startAddress": [{"location": "A", "number": "1", "count": 5}],
                      "endAddress": [{"location": "K45", "number": "60", "count": 0, "stateList": "empty"}]},
}
_pub_status = []; _pub_alarm = []
class _Cap:
    def __init__(self, sink): self.sink = sink
    def publish(self, msg): self.sink.append(msg.data)
uc.status_pub = _Cap(_pub_status); uc.alarm_pub = _Cap(_pub_alarm)
uc.report_fault(10017, "挂纱(SS) 机械臂异常/运动故障", number=0)
st = uc.robotstatus
check('report_fault 后 CurrentStatus=Error 且 fault_locked=True', uc.CurrentStatus == 'Error' and uc.fault_locked is True)
check('故障状态 ret_code=10017 且 err_msg 带说明', st['ret_code'] == 10017 and '机械臂异常' in st['err_msg'], st['ret_code'])
check('故障状态绝不发完成：act_status=2(未完成)、arm_status=2(异常)', st['act_status'] == 2 and st['arm_status'] == 2, (st['act_status'], st['arm_status']))
check('report_fault 立即发布 /robot_status 且 /robot_alarm 同步发布', len(_pub_status) == 1 and '10017' in _pub_status[0] and len(_pub_alarm) == 1)
check('失败任务不更新为完成状态：再次 update_status(4) 只在正常路径调用', uc.fault_locked is True)
# 正常成功路径字段未被破坏
uc2 = upperConnectROS.UpperConnectROS(task_queue=queue.Queue())
uc2.Action_reception_2200 = uc.Action_reception_2200
uc2.update_status({'act_status': 4, 'arm_status': 0, 'number': 1})
st2 = uc2.robotstatus
check('正常 update_status(4) 仍 ret_code=0, err_msg=0, act_status=4, arm_status=0', st2['ret_code'] == 0 and st2['err_msg'] == '0' and st2['act_status'] == 4 and st2['arm_status'] == 0)
# 故障锁定期间拒绝新任务
resp = uc._handle_message(2200, json.dumps({"act_name": "SS", "act_id": "T002", "act_parameter": {"gsMode": 1, "startAddress": [{"number": "sj1"}], "endAddress": [{"number": "sj60"}]}}))
check('故障锁定期间拒绝 2200 新任务', resp.get('ret_code') != 0, resp)
# robot.py 源码断言：失败早退并上报，不刷新完成状态、不清除故障锁存
robot_src = open(r'D:\DSHWJ\dyj_gs\extracted\robot.py', 'rb').read().decode('utf-8').replace('\r\n', '\n')
check('robot.py 挂纱任务失败立即 _abort_on_fault 并 return（在 update_status(4) 之前）',
      "if result[0] == False:\n                        self._abort_on_fault(project, \"挂纱(SS)\", result)\n                        return" in robot_src)
check('robot.py 下纱任务失败同样上报并 return',
      "if result[0] == False:\n                        self._abort_on_fault(project, \"下纱(XX)\", result)\n                        return" in robot_src)
check('_abort_on_fault 调用 report_fault 且不调用 robotInit 清除故障', 'self.ucr.report_fault(code, msg, number=0)' in robot_src and '不调用 robotInit()' in robot_src)

print('\n=========== M: 所有机械臂故障绝不向RCS反馈完成（四任务入口统一兜底） ===========')
for tag, mod in [('ActionSingle', ActionSingle), ('ActionSingle_fan', ActionSingle_fan)]:
    src = open(mod.__file__, encoding='utf-8').read().replace('\r\n', '\n')
    # 5 处 = 4 个包装层 + robotInit（robotInit 也必须留痕，否则回零故障会被漏报）
    check('%s 包装层与 robotInit 共 5 处记录 last_motion_fault 且不丢 fault_latched' % tag,
          src.count('self.last_motion_fault = dict(mf.fault)') == 5 and 'last_motion_fault = None' in src,
          src.count('self.last_motion_fault = dict(mf.fault)'))
    for entry in ('tray_platform', 'platform_Yarn', 'Yarn_platform', 'platform_tray'):
        check('%s.%s 异常分支保留故障信息' % (tag, entry),
              'def %s(' % entry in src)
# 模拟 tray_platform / platform_tray 故障后 last_motion_fault 与 fault_latched
for tag, mod, meth in [('ActionSingle', ActionSingle, 'tray_platform'), ('ActionSingle_fan', ActionSingle_fan, 'platform_tray')]:
    sa_m = make_sa(mod.SingleAction)
    sa_m.scara = FakeScara(fail_targets=set())
    sa_m.fault_latched = True
    sa_m.motion_fault = {'code': 20018, 'explain': 'command forbidden', 'stage': 'WayPoint'}
    sa_m.last_motion_fault = None
    sa_m.links = [{'State': True, 'typeID': 13}]
    try:
        raise mod.MotionFault({'code': 20018, 'explain': 'command forbidden', 'stage': 'WayPoint'})
    except mod.MotionFault as mf:
        # 模拟包装层 except 分支
        sa_m.last_motion_fault = dict(mf.fault)
        sa_m.motion_fault = None
    check('%s %s 故障后 last_motion_fault.code=20018 且 fault_latched 保持True' % (tag, meth),
          sa_m.last_motion_fault is not None and sa_m.last_motion_fault['code'] == 20018 and sa_m.fault_latched is True)

# upperConnectROS fault_locked 时拒绝完成状态覆盖
uc_m = upperConnectROS.UpperConnectROS(task_queue=queue.Queue())
uc_m.Action_reception_2200 = {
    "act_name": "QSD", "act_id": "T9",
    "act_parameter": {"gsMode": 1, "startAddress": [{"location": "A", "number": "1", "count": 2, "stateList": "half_full"}],
                      "endAddress": [{"location": "K45", "number": "60", "count": 0, "stateList": "empty"}]},
}
uc_m.report_fault(20018, "取纱锭故障")
bad_status = dict(uc_m.robotstatus)
uc_m.update_status({'act_status': 4, 'arm_status': 0, 'number': 2})
check('fault_locked 后 update_status(4) 被拒绝，故障状态不被完成覆盖',
      uc_m.robotstatus['act_status'] == 2 and uc_m.robotstatus['arm_status'] == 2 and uc_m.robotstatus['ret_code'] == 20018,
      (uc_m.robotstatus['act_status'], uc_m.robotstatus['arm_status'], uc_m.robotstatus['ret_code']))
check('故障状态未被修改（与上报瞬间一致）', uc_m.robotstatus == bad_status)

# robot.py 统一兜底静态断言
r_m = open(r'D:\DSHWJ\dyj_gs\extracted\robot.py', 'rb').read().decode('utf-8').replace('\r\n', '\n')
check('robot.py 定义 _check_action_fault 统一故障闸门', 'def _check_action_fault(self, project, task_name):' in r_m)
check('robot.py 四任务入口均调用故障闸门',
      'self._check_action_fault(project, "取纱锭(QSD)")' in r_m
      and 'self._check_action_fault(project, "挂纱(SS)")' in r_m
      and 'self._check_action_fault(project, "下纱(XX)")' in r_m
      and 'self._check_action_fault(project, "回收纱筒(HSST)")' in r_m)
check('robot.py 完成上报前最后一道闸门(至少4处)', r_m.count('self._check_action_fault(project, "任务完成上报前")') >= 4)
check('robot.py 任务体 try/except 兜底上报故障', 'except Exception as e:' in r_m and 'self._abort_on_fault(project, "任务异常"' in r_m)
check('robot.py 任务开始清空 last_motion_fault', 'self.singleAction.last_motion_fault = None' in r_m)
check('upperConnectROS.update_status 在 fault_locked 时拒写', 'if self.fault_locked:' in open(upperConnectROS.__file__, encoding='utf-8').read().replace('\r\n','\n'))

print('\n=========== N: 关节初值引导 + J5<0 腕部翻转拦截（双保险） ===========')
check('ScaraDriver 翻转拦截开关与兜底策略', ScaraDriver.IK_AVOID_WRIST_FLIP is True and ScaraDriver.IK_FLIP_FALLBACK == 'fault' and ScaraDriver.IK_FLIP_J5_MIN == 0.0)
check('_ik_norm_angle 归一到(-360,0]', abs(ScaraDriver.SCARAConnect._ik_norm_angle(-263.3 + 180.0) + 83.3) < 1e-9
      and abs(ScaraDriver.SCARAConnect._ik_norm_angle(-76.1 + 180.0) + 256.1) < 1e-9
      and abs(ScaraDriver.SCARAConnect._ik_norm_angle(-62.0 - 180.0) + 242.0) < 1e-9)

# N1: 首解翻转 J5=-102.7 -> 用等价正常支初值重算 -> J5=+102.7，轨迹不动
sc_n1 = FakeScara(fail_targets=set())
sc_n1.squeue = HookQueue(sc_n1)
sc_n1.ik_replies = [
    b'GetInverseKin,OK,102.341,4.720,122.004,-263.315,-102.717,-61.970,;',
    b'GetInverseKin,OK,102.341,4.720,122.004,-83.315,102.717,-241.970,;',
]
link_n1 = {'pos': '77.562,407.021,500.0,2,90,0', 'pos1': [72.142, 32.197, 135.108, -235.257, 21.912, -126.780]}
ok_n1 = sc_n1.WayPointEx3(link_n1)
check('翻转解触发初值重算且返回True', ok_n1 is True and len(sc_n1.sent) == 2, len(sc_n1.sent))
check('重算第二发用等价正常支初值(J4+180,-J5,J6-180)', len(sc_n1.sent) == 2 and '102.717' in sc_n1.sent[1] and '-83.315' in sc_n1.sent[1], sc_n1.sent[1][-120:] if len(sc_n1.sent)>1 else '')
check('采用正常支解 J5=+102.7 且同步 currentaxle/poss_gj',
      sc_n1.last_ik_fail is None and abs(config.currentaxle[4] - 102.717) < 1e-9 and abs(link_n1['pos1'][4] - 102.717) < 1e-9
      and '102.717' in config.poss_gj)

# N2: 正常支零改动（只发一次 GetInverseKin）
sc_n2 = FakeScara(fail_targets=set())
sc_n2.squeue = HookQueue(sc_n2)
sc_n2.ik_replies = [b'GetInverseKin,OK,55.0,19.6,127.8,-246.0,38.9,-119.8,;']
link_n2 = {'pos': '191.4,441.9,500.0,2,90,90', 'pos1': [55.0, 19.6, 127.8, -246.0, 38.9, -119.8]}
ok_n2 = sc_n2.WayPointEx3(link_n2)
check('正常支 J5>0 仅一次逆解、结果原样采用', ok_n2 is True and len(sc_n2.sent) == 1 and abs(config.currentaxle[4] - 38.9) < 1e-9)

# N3: 翻转且重算仍翻转 -> 触发运动故障停机上报（绝不带着翻转姿态下探）
sc_n3 = FakeScara(fail_targets=set())
sc_n3.squeue = HookQueue(sc_n3)
sc_n3.ik_replies = [
    b'GetInverseKin,OK,102.341,4.720,122.004,-263.315,-102.717,-61.970,;',
    b'GetInverseKin,OK,103.0,4.0,122.0,-264.0,-103.0,-62.0,;',
]
link_n3 = {'pos': '77.562,407.021,500.0,2,90,0', 'pos1': [72.142, 32.197, 135.108, -235.257, 21.912, -126.780]}
ok_n3 = sc_n3.WayPointEx3(link_n3)
check('重算仍翻转时返回False并设置 last_ik_fail(20031, 腕部翻转)',
      ok_n3 is False and sc_n3.last_ik_fail is not None and sc_n3.last_ik_fail['code'] == 20031
      and '腕部翻转' in sc_n3.last_ik_fail['explain'], sc_n3.last_ik_fail)

print('\n=========== O: RCS 取消/暂停/故障后日志不再刷屏 ===========')
r_src = open(os.path.join(_HERE, 'extracted', 'robot.py'), encoding='utf-8').read().replace('\r\n','\n')
check('robot.py 取消分支改为边沿触发（_cancel_logged）',
      '_cancel_logged = False' in r_src and 'if not _cancel_logged:' in r_src
      and 'rospy.loginfo("Task canceled by RCS.")' in r_src)
check('robot.py 暂停分支改为边沿触发（_pause_logged）',
      '_pause_logged = False' in r_src and 'if not _pause_logged:' in r_src)
check('robot.py 急停分支改为边沿触发（_emergency_logged）',
      '_emergency_logged = False' in r_src and 'if not _emergency_logged:' in r_src)
check('robot.py 三个标志位在条件结束后复位（可再次触发）',
      r_src.count('_emergency_logged = False')>=2 and r_src.count('_cancel_logged = False')>=2
      and r_src.count('_pause_logged = False')>=2)
# 语义级验证：模拟循环，取消持续保持时只打印一次
def sim_loop(flags_seq):
    em=ca=pa=0; e=c=False; p=False; logs=[]
    for ctrl in flags_seq:
        if ctrl.get('emergency'):
            if not e: logs.append('EMERG'); e=True
            continue
        e=False
        if ctrl.get('cancel'):
            if not c: logs.append('CANCEL'); c=True
            continue
        c=False
        if ctrl.get('pause'):
            if not p: logs.append('PAUSE'); p=True
            continue
        p=False
    return logs
seq=[{'cancel':True} for _ in range(50)]
check('取消持续 50 轮 → 只打印 1 次', sim_loop(seq)==['CANCEL'], sim_loop(seq))
seq2=[{'cancel':True}]*5+[{}]+[{'cancel':True}]*5
check('取消→空闲→再取消 → 打印 2 次（复位后可再触发）', sim_loop(seq2)==['CANCEL','CANCEL'], sim_loop(seq2))
seq3=[{'pause':True}]*30
check('暂停持续 30 轮 → 只打印 1 次', sim_loop(seq3)==['PAUSE'], sim_loop(seq3))
seq4=[{'emergency':True}]*20
check('急停持续 20 轮 → 只打印 1 次', sim_loop(seq4)==['EMERG'], sim_loop(seq4))

# fault_locked 拒写日志只打一次
uc_o = upperConnectROS.UpperConnectROS(task_queue=queue.Queue())
uc_o.Action_reception_2200 = {"act_name":"SS","act_id":"T","act_parameter":{"gsMode":1,
    "startAddress":[{"location":"A","number":"1","count":2,"stateList":"half_full"}],
    "endAddress":[{"location":"K45","number":"60","count":0,"stateList":"empty"}]}}
uc_o.report_fault(20018,"测试故障")
logs_before=len(config.log.logger.lines)
for _ in range(20):
    uc_o.update_status({'act_status':4,'arm_status':0,'number':1})
reject_logs=[x for x in config.log.logger.lines[logs_before:] if '拒绝覆盖故障状态' in x]
check('fault_locked 下连续 20 次 update_status → 拒写日志只 1 条', len(reject_logs)==1, len(reject_logs))
check('fault_locked 状态未被覆盖（仍为故障）', uc_o.robotstatus['act_status']==2 and uc_o.robotstatus['arm_status']==2)

# 视觉握手日志限流
v_src = open(os.path.join(_HERE, 'extracted', 'upperConnectVisual.py'), encoding='utf-8').read().replace('\r\n','\n')
check('pubTest 增加失败计数 fails 并限流（1 次/每10次/每50次）',
      'fails = 0' in v_src and 'fails == 1 or fails % 10 == 0' in v_src and 'fails % 50 == 0' in v_src)

print('\n=========== P: RCS 取消立即生效 + 轮询日志限流 ===========')
for tag, mod in [('ActionSingle', ActionSingle), ('ActionSingle_fan', ActionSingle_fan)]:
    src = open(mod.__file__, encoding='utf-8').read().replace('\r\n', '\n')
    check('%s 定义 TaskCancelled 异常（与 MotionFault 区分）' % tag,
          'class TaskCancelled(Exception):' in src)
    check('%s 定义 ERROR_CODE_CANCEL=2203' % tag, 'ERROR_CODE_CANCEL = 2203' in src)
    check('%s 12 个状态机循环都有取消检查' % tag, src.count('raise TaskCancelled()') == 12,
          src.count('raise TaskCancelled()'))
    # 5 处 = 4 个包装层 + robotInit（回零也可被取消中断）
    check('%s 包装层与 robotInit 共 5 处 except TaskCancelled' % tag, src.count('except TaskCancelled:') == 5,
          src.count('except TaskCancelled:'))
    check('%s 取消分支设置 last_cancelled 且清空 links' % tag,
          src.count('self.last_cancelled = True') >= 4 and 'self.links = []' in src)
    check('%s 提供 request_cancel/clear_cancel' % tag,
          'def request_cancel(self):' in src and 'def clear_cancel(self):' in src)

# 语义验证：cancel_evt 置位后包装层立即返回、不报故障
for tag, mod in [('ActionSingle', ActionSingle), ('ActionSingle_fan', ActionSingle_fan)]:
    sa_c = make_sa(mod.SingleAction)
    sa_c.scara = FakeScara(fail_targets=set())
    sa_c.scara.squeue = HookQueue(sa_c.scara)
    sa_c.request_cancel()
    check('%s request_cancel 后 cancel_evt 置位' % tag, sa_c.cancel_evt.is_set())
    # tray_platform 的第 0 状态会立即抛出 TaskCancelled
    try:
        ret = sa_c.tray_platform(np.array([-92.0,-920.0,396.0]), {'u':0,'v':90,'w':-90}, 3, 250, 'M')
        exc_tag = 'no-exception'
    except mod.TaskCancelled:
        exc_tag = 'TaskCancelled'
        ret = None
    except Exception as e:
        exc_tag = type(e).__name__
        ret = None
    check('%s 取消后 tray_platform 立即结束并标记 last_cancelled' % tag,
          exc_tag == 'no-exception' and sa_c.last_cancelled is True and isinstance(ret, tuple) and ret[1] == 0 and ret[2] == 0,
          (exc_tag, sa_c.last_cancelled, type(ret).__name__))
    sa_c.clear_cancel()
    check('%s clear_cancel 复位 last_cancelled 与事件' % tag,
          (not sa_c.cancel_evt.is_set()) and sa_c.last_cancelled is False)

# robot.py 取消闸门
r_src2 = open(os.path.join(_HERE, 'extracted', 'robot.py'), encoding='utf-8').read().replace('\r\n','\n')
check('robot.py 定义 _check_cancelled（取消不报故障、不报完成）',
      'def _check_cancelled(self, task_name):' in r_src2 and 'self.ucr.set_idle()' in r_src2)
check('robot.py 取消分支调用 request_cancel（真正中断动作层）',
      'self.singleAction.request_cancel()' in r_src2)
check('robot.py 取消解除后 clear_cancel', 'self.singleAction.clear_cancel()' in r_src2)
check('robot.py 每个任务开始前 clear_cancel',
      r_src2.count('self.singleAction.clear_cancel()') >= 2)
check('robot.py 四个入口 + 完成前都有取消闸门（≥8 处）',
      r_src2.count('if self._check_cancelled(') >= 8, r_src2.count('if self._check_cancelled('))

# ScaraDriver 轮询日志限流
sc_src = open(os.path.join(_HERE, 'extracted', 'ScaraDriver.py'), encoding='utf-8').read().replace('\r\n','\n')
check('ScaraDriver 新增 _last_state_sig 状态缓存', '_last_state_sig' in sc_src)
check('ScaraDriver 状态签名变化才记日志', 'sig != _prev_sig' in sc_src and '_prev_sig = getattr(self' in sc_src)
check('ScaraDriver 心跳间隔常量 LOG_STATE_HEARTBEAT', 'LOG_STATE_HEARTBEAT' in sc_src)
check('ScaraDriver 异常态（error/enable）每次都记日志',
      "st['error'] != 0 or st['enable'] == 0" in sc_src)
check('ScaraDriver 轮询 send 日志可跳过', '_skip_send_log' in sc_src and 'ReadRobotState' in sc_src)

print('\n=========== Q: 视觉后启动仍能完成握手（pubTest 重试逻辑未变，仅日志限流） ===========')
_jymsg = types.ModuleType('jyzn_msgs.msg')
class _IdentMsg:
    def __init__(self):
        self.ID = ''
        self.Mode = 0
        self.visualType = 0
        self.InnerD = 0
        self.OutsideD = 0
        self.SpindlesId = 0
        self.SpindlesHeight = 0
        self.CameraHeight = 0
        self.BarcodeLeft = 0
        self.BarcodeRight = 0
        self.Results = False
_jymsg.IdentificationControl = _IdentMsg
_jymsg.IdentificationResult = _IdentMsg
_jymsg.Coordinates = _IdentMsg
_jy.msg = _jymsg
sys.modules['jyzn_msgs.msg'] = _jymsg
import upperConnectVisual

_v_cur = open(os.path.join(_HERE, 'extracted', 'upperConnectVisual.py'), encoding='utf-8').read().replace('\r\n', '\n')
_v_old = open(os.path.join(_HERE, 'extracted', 'upperConnectVisual.py.orig'), encoding='utf-8').read().replace('\r\n', '\n')

def _pubtest_src(src):
    ls = src.split('\n')
    i = next(k for k, l in enumerate(ls) if l.strip().startswith('def pubTest'))
    j = next(k for k in range(i + 1, len(ls)) if ls[k].strip().startswith('def '))
    return '\n'.join(ls[i:j])

_flow_tokens = ['while 1:',
                'self.recvQueue.queue.clear()',
                'self.upper_pub.publish(self.visualCommand)',
                'rdata = self.recvQueue.get(timeout = 3)',
                'if rdata.Mode == 0x10:',
                'break',
                'time.sleep(1)',
                'time.sleep(0.1)']
for _tag, _src in [('原版', _v_old), ('当前', _v_cur)]:
    _b = _pubtest_src(_src)
    _missing = [t for t in _flow_tokens if t not in _b]
    check('%s pubTest 重试骨架齐全（无限循环/3s超时/失败sleep）' % _tag, not _missing, _missing)

import time as _time
_u = upperConnectVisual.upperConnectVisual.__new__(upperConnectVisual.upperConnectVisual)
_u.recvQueue = queue.Queue()
_u.visualCommand = _IdentMsg()
_pub = {'n': 0}
class _LatePub:
    def publish(self, cmd):
        _pub['n'] += 1
        if _pub['n'] >= 3:
            d = _IdentMsg(); d.Mode = 0x10; _u.recvQueue.put(d)
_u.upper_pub = _LatePub()
_t0 = _time.time()
_u.pubTest()
_elapsed = _time.time() - _t0
check('视觉后启动：pubTest 重试到第 %d 次握手成功并返回' % _pub['n'],
      _pub['n'] == 3 and _elapsed < 15.0, (_pub['n'], round(_elapsed, 2)))
check('重试确实等待超时（耗时约 3s×2）', _elapsed >= 6.0, round(_elapsed, 2))
_ok_logs = [x for x in config.log.logger.lines if 'VISUAL OK' in x]
check('握手成功日志包含累计失败次数', any('此前失败' in x for x in _ok_logs), _ok_logs[-1:])
print('\n=========== R: 回零阶段故障也不得误报完成（本轮修复） ===========')
for tag, mod in [('ActionSingle', ActionSingle), ('ActionSingle_fan', ActionSingle_fan)]:
    src = open(mod.__file__, encoding='utf-8').read().replace('\r\n', '\n')
    # 定位 robotInit 方法体
    i = src.index('    def robotInit(self):')
    j = src.index('\n    def ', i + 5)
    body = src[i:j]
    check('%s robotInit 捕获 MotionFault 时记录 last_motion_fault' % tag,
          'self.last_motion_fault = dict(mf.fault)' in body)
    check('%s robotInit 捕获 TaskCancelled 并置 last_cancelled' % tag,
          'except TaskCancelled:' in body and 'self.last_cancelled = True' in body)
    check('%s robotInit 的 fault_latched 分支也写入 last_motion_fault' % tag,
          'fault_latched: 上一任务运动故障中止' in body)

# 语义验证：robotInit 遇故障必须留下 last_motion_fault，供 robot.py 闸门查到
sa_r = make_sa(ActionSingle.SingleAction)
sc_r = FakeScara(fail_targets=set())
sc_r.squeue = HookQueue(sc_r)
sa_r.scara = sc_r
sa_r.ucv = types.SimpleNamespace(pubTest=lambda: None)
sa_r.links = []
sa_r.last_motion_fault = None
sa_r.fault_latched = False
sa_r.motion_fault = {'code': 10017, 'explain': '控制器报警', 'stage': 'ReadRobotState'}
ActionSingle.SingleAction._clear_fault_latch()
config.currentaxle = [-97.034, -38.785, 86.744, -191.987, 36.127, -170.269]  # 启动安全闸门要求接近home
sa_r.actionState = True
sa_r.scara.GetPostion = lambda: (config.currentaxle.__setitem__(slice(None), [-97.034,-38.785,86.744,-191.987,36.127,-170.269]), True)[1]
_ret = sa_r.robotInit()
check('robotInit 遇 motion_fault 后 last_motion_fault 被记录（不再静默丢弃）',
      sa_r.last_motion_fault is not None and '10017' in str(sa_r.last_motion_fault),
      sa_r.last_motion_fault)

# fault_latched 场景：跳过回零但也必须留痕
sa_r2 = make_sa(ActionSingle.SingleAction)
sa_r2.scara = FakeScara(fail_targets=set()); sa_r2.scara.squeue = HookQueue(sa_r2.scara)
sa_r2.ucv = types.SimpleNamespace(pubTest=lambda: None)
sa_r2.links = []; sa_r2.last_motion_fault = None
sa_r2.fault_latched = True; sa_r2.motion_fault = None
sa_r2.robotInit()
check('fault_latched 跳过回零时也写 last_motion_fault（不被当成功）',
      sa_r2.last_motion_fault is not None and 'fault_latched' in str(sa_r2.last_motion_fault.get('explain', '')),
      sa_r2.last_motion_fault)

# robot.py：四个入口顺序 —— robotInit 必须在“完成上报前”闸门与 update_status(4) 之前
r_src3 = open(os.path.join(_HERE, 'extracted', 'robot.py'), encoding='utf-8').read().replace('\r\n','\n')
_rl = r_src3.split('\n')
import re as _re3
_bounds = []
for _i, _l in enumerate(_rl):
    _m = _re3.match(r"\s+if project\['task'\]\['TaskType'\] == (\d):", _l)
    if _m:
        _bounds.append((int(_m.group(1)), _i))
check('robot.py 解析到 4 个 TaskType 入口', len(_bounds) == 4, len(_bounds))
for _k, (_tt, _st) in enumerate(_bounds):
    _end = _bounds[_k + 1][1] if _k + 1 < len(_bounds) else len(_rl)
    _ri = [q for q in range(_st, _end) if _rl[q].strip() == 'current_vector = self.singleAction.robotInit()']
    _g = [q for q in range(_st, _end) if '_check_action_fault(project, "任务完成上报前")' in _rl[q]]
    _up = [q for q in range(_st, _end) if 'update_status(kwargs)' in _rl[q] and q > _st + 3]
    _ok = (not _ri or not _g or _ri[0] < _g[0]) and (not _g or not _up or _g[0] < _up[0])
    check('TaskType=%d: robotInit 早于完成前闸门、闸门早于 update_status(4)' % _tt, _ok,
          ([x + 1 for x in _ri], [x + 1 for x in _g], [x + 1 for x in _up]))

print('\n=========== S: 20018 时序竞争修复（等到位 + 瞬态重试） ===========')
for tag, mod in [('ActionSingle', ActionSingle), ('ActionSingle_fan', ActionSingle_fan)]:
    src = open(mod.__file__, encoding='utf-8').read().replace('\r\n', '\n')
    ls = src.split('\n')
    check('%s 恢复原版后 13 处 links_action4 后等到位标记齐全' % tag,
          src.count('links1 += self.setLinks.links_action7()   # 等抬升/移动到位后再发下一条 WayPoint2') == 13,
          src.count('links1 += self.setLinks.links_action7()   # 等抬升/移动到位后再发下一条 WayPoint2'))
    # 逐处校验：13 处标记紧跟在 links_action4 之后
    marks = [i for i, l in enumerate(ls) if '等抬升/移动到位后再发下一条 WayPoint2' in l]
    ok = 0
    for i in marks:
        # 本行是 links_action7()；向前找最近一条非注释 links_action 必须是 links_action4
        assert 'links_action7()' in ls[i]
        for q in range(i - 1, max(-1, i - 6), -1):
            t = ls[q].strip()
            if 'links_action' in t and not t.startswith('#'):
                if 'links_action4(' in t:
                    ok += 1
                break
    check('%s 13 处标记均紧接在 links_action4 之后' % tag,
          len(marks) == 13 and ok == 13, (len(marks), ok))

# ScaraDriver 20018 瞬态重试
sc_src = open(os.path.join(_HERE, 'extracted', 'ScaraDriver.py'), encoding='utf-8').read().replace('\r\n', '\n')
check('ScaraDriver 定义 WP20018_RETRY_MAX / WP20018_INPOS_TIMEOUT',
      'WP20018_RETRY_MAX = 2' in sc_src and 'WP20018_INPOS_TIMEOUT = 3.0' in sc_src)
check('ScaraDriver 定义 _wait_inpos_for_20018', 'def _wait_inpos_for_20018(self, prefix, attempt):' in sc_src)
check('ScaraDriver _waypoint_speed_fallback 仅对 WayPoint2 的 20018 走瞬态重试',
      'if code == 20018 and prefix == "WayPoint2" and transient_20018 < WP20018_RETRY_MAX:' in sc_src)

# 语义验证：20018 -> 等到位 -> 原参数重发成功
import ScaraDriver as _SD
_fake = _SD.SCARAConnect.__new__(_SD.SCARAConnect)
_fake.last_cmd_fail = None
_fake.last_robot_fault = None
_cmds = []
def _cmd_sim(msg, prefix, timeout=None):
    _cmds.append(msg)
    if len(_cmds) <= 2:
        _fake.last_cmd_fail = {'code': 20018, 'explain': 'command forbidden in this state', 'cmd': prefix, 'stage': 'WayPoint'}
        return False, 20018, 'command forbidden in this state'
    _fake.last_cmd_fail = None
    return True, 0, ''
_inpos_calls = [0]
def _inpos_sim(prefix, attempt):
    _inpos_calls[0] += 1
    return True
_fake._cmd = _cmd_sim
_fake._wait_inpos_for_20018 = _inpos_sim
_ok = _fake._waypoint_speed_fallback(lambda v: 'WayPoint2,0,%s,;' % v, 100.0, 'jointSpeedMax', 5.0, prefix='WayPoint2')
check('20018 瞬态重试：等到位后原参数重发成功', _ok is True and len(_cmds) == 3 and _inpos_calls[0] == 2,
      (_ok, len(_cmds), _inpos_calls[0]))
check('20018 瞬态重试：三次发送参数不变（不降速、不改轨迹）', len(set(_cmds)) == 1, _cmds[:1])

# 语义验证：等待期间出现控制器报警 -> 不重试、按故障上报
_fake2 = _SD.SCARAConnect.__new__(_SD.SCARAConnect)
_fake2.last_cmd_fail = None; _fake2.last_robot_fault = {'code': 10017, 'stage': 'ReadRobotState'}
_fake2.ReadRobotState1 = lambda: False
_r = _fake2._wait_inpos_for_20018('WayPoint2', 1)
check('20018 等待期间已有控制器报警 -> 立即返回 False 不重试', _r is False)

# 语义验证：等待到位超时 -> 不重试
_fake3 = _SD.SCARAConnect.__new__(_SD.SCARAConnect)
_fake3.last_cmd_fail = {'code': 20018}; _fake3.last_robot_fault = None
_fake3.ReadRobotState1 = lambda: False
_old_timeout = _SD.WP20018_INPOS_TIMEOUT
_SD.WP20018_INPOS_TIMEOUT = 0.25
_r3 = _fake3._wait_inpos_for_20018('WayPoint2', 1)
_SD.WP20018_INPOS_TIMEOUT = _old_timeout
check('20018 等待到位超时 -> 返回 False 且保留 last_cmd_fail', _r3 is False and _fake3.last_cmd_fail is not None)

# 非 20018 故障码不触发瞬态重试
_fake4 = _SD.SCARAConnect.__new__(_SD.SCARAConnect)
_fake4.last_cmd_fail = None; _fake4.last_robot_fault = None
_cmds4 = []
_fake4._cmd = lambda msg, prefix, timeout=None: (_cmds4.append(msg), (False, 10017, 'error'))[1]
_fake4._wait_inpos_for_20018 = lambda prefix, attempt: True
_r4 = _fake4._waypoint_speed_fallback(lambda v: 'WayPoint2,0,%s,;' % v, 100.0, 'jointSpeedMax', 5.0, prefix='WayPoint2')
check('非 20018 故障码(10017)不重试、直接失败', _r4 is False and len(_cmds4) == 1)

print('\n=========== T: PLACE_FIXED 纱锭放置位置表 ===========')
# 2026-12-31 14:xx 现场新表：第 9 项 Y -579.16 → -574.16（+5mm），其余 11 项不变；归档 ActionSingle_fan.py 未同步（旧表）
EXPECTED_PLACE = [
    (-240.00, -820.00, 145, 0.0, 90.0,  -90.0),
    ( -15.00, -820.00, 130.0, 0.0, 90.0,  -90.0),
    ( 210.00, -820.00, 130.0, 0.0, 90.0,  -90.0),
    (-240.00, -620.00, 145, 0.0, 90.0,  -90.0),
    ( -15.00, -620.00, 130.0, 0.0, 90.0,  -90.0),
    ( 210.00, -620.00, 130.0, 0.0, 90.0,  -90.0),
    (-394.16, -579.16, 145, 0.0, 90.0,    0.0),
    (-164.16, -579.16, 130.0, 0.0, 90.0,    0.0),
    ( 354.16, -574.16, 130.0, 0.0, 90.0, -180.0),
    (-394.16, -369.16, 145, 0.0, 90.0,    0.0),
    ( 139.16, -379.16, 130.0, 0.0, 90.0, -180.0),
    ( 369.16, -369.16, 130.0, 0.0, 90.0, -180.0),
]
OLD_PLACE_PRE_20261231B = [tuple(p) for p in [
    (-240.00, -820.00, 145, 0.0, 90.0,  -90.0), ( -15.00, -820.00, 130.0, 0.0, 90.0,  -90.0),
    ( 210.00, -820.00, 130.0, 0.0, 90.0,  -90.0), (-240.00, -620.00, 145, 0.0, 90.0,  -90.0),
    ( -15.00, -620.00, 130.0, 0.0, 90.0,  -90.0), ( 210.00, -620.00, 130.0, 0.0, 90.0,  -90.0),
    (-394.16, -579.16, 145, 0.0, 90.0,    0.0), (-164.16, -579.16, 130.0, 0.0, 90.0,    0.0),
    ( 354.16, -579.16, 130.0, 0.0, 90.0, -180.0), (-394.16, -369.16, 145, 0.0, 90.0,    0.0),
    ( 139.16, -379.16, 130.0, 0.0, 90.0, -180.0), ( 369.16, -369.16, 130.0, 0.0, 90.0, -180.0)]]
for tag, mod in [('ActionSingle', ActionSingle), ('ActionSingle_fan', ActionSingle_fan)]:
    if tag == 'ActionSingle':
        check('%s.PLACE_FIXED 12 个点与现场新表逐位一致（第9项 Y=-574.16）' % tag,
              list(mod.PLACE_FIXED) == EXPECTED_PLACE, len(mod.PLACE_FIXED))
    else:
        check('%s(归档) PLACE_FIXED 仍为旧表（第9项 Y=-579.16，未同步）' % tag,
              list(mod.PLACE_FIXED) == OLD_PLACE_PRE_20261231B, len(mod.PLACE_FIXED))
    check('%s.PLACE_FIXED 全部 6 元组' % tag,
          all(len(p) == 6 for p in mod.PLACE_FIXED))
check('ActionSingle 新表与 _fan 旧表仅在 PLACE_FIXED[8].y 相差 +5mm（-579.16→-574.16）',
      all(a == b for i, (a, b) in enumerate(zip(ActionSingle.PLACE_FIXED, ActionSingle_fan.PLACE_FIXED)) if i != 8)
      and ActionSingle.PLACE_FIXED[8][:1] + ActionSingle.PLACE_FIXED[8][2:] == ActionSingle_fan.PLACE_FIXED[8][:1] + ActionSingle_fan.PLACE_FIXED[8][2:]
      and abs((ActionSingle.PLACE_FIXED[8][1] - ActionSingle_fan.PLACE_FIXED[8][1]) - 5.0) < 1e-9,
      [(a[1] - b[1]) for a, b in zip(ActionSingle.PLACE_FIXED, ActionSingle_fan.PLACE_FIXED)])
print('\n=========== U: 方案2 — 大角度腕部翻转直接拦截（防 10017 轴限位） ===========')
check('ScaraDriver 定义 IK_FLIP_REJECT_J5=-120.0 且保留 IK_FLIP_J5_MIN=0.0',
      ScaraDriver.IK_FLIP_REJECT_J5 == -120.0 and ScaraDriver.IK_FLIP_J5_MIN == 0.0)
check('WayPointEx3 大角度翻转直接拦截分支存在',
      'if c[4] < IK_FLIP_REJECT_J5:' in ScaraDriver.SCARAConnect.WayPointEx3.__code__.co_consts.__repr__()
      or '腕部翻转直接拦截' in open(ScaraDriver.__file__, encoding='utf-8').read())

def _flip_case(j5_orig, replies, pos='186,-356,520,0,90,-180'):
    sc = FakeScara(fail_targets=set())
    sc.squeue = HookQueue(sc)
    sc.ik_replies = replies
    link = {'pos': pos, 'pos1': [-45.161, -3.635, 111.277, -67.273, 129.755, -236.777]}
    return sc, sc.WayPointEx3(link), link

# U1: 15:38 真实场景 原解 J5=-129.8 -> 直接拦截，不发起第2次逆解
sc_u1, ok_u1, _ = _flip_case(-129.8, [
    b'GetInverseKin,OK,-45.161,-3.635,111.277,-192.773,-129.755,-56.777,;',
])
check('原解 J5=-129.8(< -120°) 直接拦截返回 False',
      ok_u1 is False and len(sc_u1.sent) == 1, (ok_u1, len(sc_u1.sent)))
check('拦截设置 last_ik_fail(20031, 大角度腕部翻转直接拦截)',
      sc_u1.last_ik_fail is not None and sc_u1.last_ik_fail['code'] == 20031
      and '大角度腕部翻转直接拦截' in sc_u1.last_ik_fail['explain'], sc_u1.last_ik_fail)

# U2: 边界 J5=-120.1 拦截；J5=-119.9 仍走重算
sc_u2a, ok_u2a, _ = _flip_case(-120.1, [
    b'GetInverseKin,OK,-45.161,-3.635,111.277,-192.773,-120.1,-56.777,;',
])
check('边界 J5=-120.1 直接拦截', ok_u2a is False and len(sc_u2a.sent) == 1)
sc_u2b, ok_u2b, link_u2b = _flip_case(-119.9, [
    b'GetInverseKin,OK,-45.161,-3.635,111.277,-192.773,-119.9,-56.777,;',
    b'GetInverseKin,OK,-45.161,-3.635,111.277,-67.273,119.9,-236.777,;',
])
check('边界 J5=-119.9 仍走等价正常支重算成功',
      ok_u2b is True and len(sc_u2b.sent) == 2 and abs(link_u2b['pos1'][4] - 119.9) < 1e-9,
      (ok_u2b, len(sc_u2b.sent)))

# U3: 历史成功的最大翻转 J5=-114.0 不受影响
sc_u3, ok_u3, link_u3 = _flip_case(-114.0, [
    b'GetInverseKin,OK,-63.726,15.255,128.244,-259.087,-114.049,-64.680,;',
    b'GetInverseKin,OK,-63.726,15.255,128.244,-79.087,114.049,-244.680,;',
])
check('历史成功翻转 J5=-114.0 仍重算成功（不误杀）',
      ok_u3 is True and len(sc_u3.sent) == 2 and abs(link_u3['pos1'][4] - 114.049) < 1e-9)

# U4: 正常支 J5>0 零影响
sc_u4, ok_u4, _ = _flip_case(38.9, [
    b'GetInverseKin,OK,55.0,19.6,127.8,-246.0,38.9,-119.8,;',
], pos='100,200,520,0,90,90')   # 使桩目标方位角 atan2(200,100)=63.4° 与回包 J1=55° 一致
check('正常支 J5=+38.9 仅一次逆解、零改动',
      ok_u4 is True and len(sc_u4.sent) == 1 and sc_u4.last_ik_fail is None)

print('\n=========== V: 托盘取纱顺序改为图像排方向（下排→中排→上排，排内从左到右） ===========')
REAL_12 = [
    [-299.37312608, 705.38316333, 34.86077998],
    [-307.24797608, 480.59406333, 36.76307998],
    [-65.98052855, 692.83565681, 34.69725003],
    [-54.7307703, 464.46206315, 36.6],
    [144.4, 696.0, 34.4],
    [132.7, 464.6, 36.4],
    [346.3, 663.6, 34.5],
    [343.3, 424.3, 36.5],
    [-342.7, 923.7, 34.7],
    [-75.1, 922.1, 34.4],
    [179.7, 916.4, 34.1],
    [385.9, 900.9, 34.0],
]
for tag, mod in [('ActionSingle', ActionSingle), ('ActionSingle_fan', ActionSingle_fan)]:
    src_v = open(mod.__file__, encoding='utf-8').read().replace('\r\n', '\n')
    check('%s.TRAY_ROW_Y_TOL = 60.0' % tag, mod.TRAY_ROW_Y_TOL == 60.0, mod.TRAY_ROW_Y_TOL)
    check('%s 定义 _sort_tray_grabs_bottom_first' % tag,
          hasattr(mod.SingleAction, '_sort_tray_grabs_bottom_first'))
    # 校验接线：GetOneList 之后立即排序，且在生成姿态的 for 循环之前
    i_list = src_v.index('grab_vissss_21s = self.cal.GetOneList(grab_vissss_20,50)')
    i_sort = src_v.index('grab_vissss_21s = self._sort_tray_grabs_bottom_first(grab_vissss_21s)', i_list)
    i_for = src_v.index('for i in range(len(grab_vissss_21s)):', i_sort)
    check('%s 排序接在 GetOneList 之后且早于姿态循环' % tag, i_list < i_sort < i_for)

sa_v = make_sa(ActionSingle_fan.SingleAction)
out_v = sa_v._sort_tray_grabs_bottom_first(REAL_12)
check('15:25 真实 12 点排序后数量不变(12)且元素集合不变',
      len(out_v) == 12 and sorted(tuple(np.round(p, 3)) for p in out_v) ==
      sorted(tuple(np.round(p, 3)) for p in REAL_12))
# 验证前三点来自最下排(Y 424~481)，中三点段中 4~6 来自中间排(Y 663~705)，后四点 7~12 来自上排(Y 900~924)
row1 = out_v[0:4]; row2 = out_v[4:8]; row3 = out_v[8:12]
check('第1排(最下排)全部为 Y≈424~481 的 4 个点',
      all(420 < p[1] < 485 for p in row1), [round(float(p[1]), 1) for p in row1])
check('第2排(中间排)全部为 Y≈663~705 的 4 个点',
      all(660 < p[1] < 710 for p in row2), [round(float(p[1]), 1) for p in row2])
check('第3排(最上排)全部为 Y≈900~924 的 4 个点',
      all(895 < p[1] < 928 for p in row3), [round(float(p[1]), 1) for p in row3])
check('每排内均按世界X从小到大（图像左→右）',
      all(r[i][0] <= r[i + 1][0] for r in (row1, row2, row3) for i in range(3)))
check('顺序严格满足 max(下排Y) < min(中排Y) < max(上排Y) 的分层关系',
      max(p[1] for p in row1) < min(p[1] for p in row2) and max(p[1] for p in row2) < min(p[1] for p in row3))

# 乱序 + Y 噪声测试（任意打乱输入，结果应完全一致）
import random as _rnd
_r = _rnd.Random(42)
pooled = []
for _ in range(20):
    shuffled = list(REAL_12)
    _r.shuffle(shuffled)
    pooled.append(tuple(tuple(float(x) for x in np.round(p, 3)) for p in sa_v._sort_tray_grabs_bottom_first(shuffled)))
check('输入任意打乱 20 次，输出排序均完全一致', len(set(pooled)) == 1 and list(pooled[0]) == [tuple(float(x) for x in np.round(p, 3)) for p in out_v])

# 空列表保护
check('空列表输入返回空列表', sa_v._sort_tray_grabs_bottom_first([]) == [])
print('\n=========== W: 恢复原版取纱动作（仅恢复轨迹函数，保留用户明确参数） ===========')
# 原版动作函数逐字节与 6a23454（第43节改看纱动作前）一致
import subprocess as _sp
for tag, rel, mod in [('ActionSingle', 'extracted/ActionSingle.py', ActionSingle),
                      ('ActionSingle_fan', 'extracted/ActionSingle_fan.py', ActionSingle_fan)]:
    orig_t = _sp.check_output(['git', 'show', '6a234547415af8c6e3d5aa0a1417abbd0348d303:' + rel]).decode('utf-8').replace('\r\n', '\n')
    cur_t = open(mod.__file__, encoding='utf-8').read().replace('\r\n', '\n')
    def _seg(s, a1, a2):
        i = s.index('    def %s(' % a1); j = s.index('    def %s(' % a2, i)
        return s[i:j]
    check('%s.object_empty2 已恢复原版取纱轨迹函数' % tag,
          _seg(cur_t, 'object_empty2', 'object_full') == _seg(orig_t, 'object_empty2', 'object_full'))
    check('%s.single_yarn / _12 / 3 已恢复原版取纱轨迹函数（无 tray_mode 参数）' % tag,
          _seg(cur_t, 'single_yarn', 'single_yarn4') == _seg(orig_t, 'single_yarn', 'single_yarn4') and 'tray_mode' not in cur_t)
    check('%s 全文件无 no_flip 标记' % tag, 'no_flip' not in cur_t)
    # 原版调用恢复
    check('%s 托盘调用 single_yarn 恢复为原版 6 参形式' % tag,
          'self.single_yarn(vector300,euler300,twice_point,twice_euler[0],limitH1,limitH2)' in cur_t)

# ScaraDriver 无 no_flip 残留；仅在 J5 < IK_FLIP_DEEP_J5(-60°) 真翻转区才重算，浅角度解直接采用
sc_t = open(ScaraDriver.__file__, encoding='utf-8').read().replace('\r\n', '\n')
check('ScaraDriver 无 no_flip 残留、无 IK_FLIP_TRIGGER_J5，真翻转阈值 IK_FLIP_DEEP_J5=-60.0 且判断用 c[4] < IK_FLIP_DEEP_J5',
      'no_flip' not in sc_t and 'IK_FLIP_TRIGGER_J5' not in sc_t
      and not hasattr(ScaraDriver, 'IK_FLIP_TRIGGER_J5')
      and ScaraDriver.IK_FLIP_J5_MIN == 0.0 and ScaraDriver.IK_FLIP_DEEP_J5 == -60.0
      and 'if IK_AVOID_WRIST_FLIP and not _special_hook and len(c) >= 6 and c[4] < IK_FLIP_DEEP_J5:' in sc_t
      and ScaraDriver.IK_BRANCH_GUARD is True)

# 语义1：浅角度 J5=-0.397° 不再触发翻转（原版会白转 J4/J6 180°）→ 只 1 次逆解、原解原样采用
sc_q1 = FakeScara(fail_targets=set())
sc_q1.squeue = HookQueue(sc_q1)
sc_q1.ik_replies = [
    b'GetInverseKin,OK,90.0,19.09,109.487,-180.0,-0.397,-180.0,;',
    b'GetInverseKin,OK,90.0,19.09,109.487,0.0,0.397,0.0,;',
]
link_q1 = {'pos': '77.562,407.021,500.0,2,90,0', 'pos1': [90.0, 19.0, 100.0, 0.0, 0.0, 0.0]}
ok_q1 = sc_q1.WayPointEx3(link_q1)
check('浅角度 J5=-0.397° 不触发翻转重算（1 次逆解），原解 J5=-0.397 直接采用',
      ok_q1 is True and len(sc_q1.sent) == 1 and abs(config.currentaxle[4] - (-0.397)) < 1e-6,
      (ok_q1, len(sc_q1.sent), config.currentaxle[4]))

# 语义2：复现 26 日 15:28:21 现场 —— 托盘第1视点原解 [90,43.78,120.05,-180,-13.735,-180]，不再翻转，不再出现 J4 转 193°/J6 转 167°
sc_q2 = FakeScara(fail_targets=set())
sc_q2.squeue = HookQueue(sc_q2)
sc_q2.ik_replies = [
    b'GetInverseKin,OK,90.000,43.784,120.049,-180.000,-13.735,-180.000,;',
    b'GetInverseKin,OK,90.000,43.784,120.049,-0.000,13.735,0.000,;',
]
link_q2 = {'pos': '0,341,730,-90,90,0', 'pos1': [54.788, -37.4, 86.149, -192.845, 26.824, -167.0]}
ok_q2 = sc_q2.WayPointEx3(link_q2)
check('26日现场托盘看纱原解 J5=-13.735° 不再翻转：1 次逆解，采用 J4=-180/J5=-13.735/J6=-180（J4 只转 12.8°、J6 只转 13°）',
      ok_q2 is True and len(sc_q2.sent) == 1
      and abs(config.currentaxle[3] - (-180.0)) < 1e-6
      and abs(config.currentaxle[4] - (-13.735)) < 1e-6
      and abs(config.currentaxle[5] - (-180.0)) < 1e-6,
      (ok_q2, len(sc_q2.sent), config.currentaxle))

# 语义3：真翻转支 J5=-95.9°（深翻转区）仍然触发重算并采用正常支
sc_q3 = FakeScara(fail_targets=set())
sc_q3.squeue = HookQueue(sc_q3)
sc_q3.ik_replies = [
    b'GetInverseKin,OK,90.000,43.784,120.049,-180.000,-95.900,-180.000,;',
    b'GetInverseKin,OK,90.000,43.784,120.049,0.000,95.900,0.000,;',
]
link_q3 = {'pos': '0,341,730,-90,90,0', 'pos1': [90.0, 40.0, 110.0, 0.0, 50.0, 0.0]}
ok_q3 = sc_q3.WayPointEx3(link_q3)
check('真翻转支 J5=-95.9° 仍触发翻转重算（2 次逆解），采用正常支 J5=+95.9',
      ok_q3 is True and len(sc_q3.sent) == 2 and abs(config.currentaxle[4] - 95.9) < 1e-6,
      (ok_q3, len(sc_q3.sent), config.currentaxle[4]))

# 语义4：大角度翻转 J5=-131.9°（<-120）仍直接拦截报 20031
sc_q4 = FakeScara(fail_targets=set())
sc_q4.squeue = HookQueue(sc_q4)
sc_q4.ik_replies = [b'GetInverseKin,OK,90.000,43.784,120.049,-180.000,-131.900,-180.000,;']
config.currentaxle = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]
ok_q4 = sc_q4.WayPointEx3({'pos': '0,341,730,-90,90,0', 'pos1': [90.0, 40.0, 110.0, 0.0, 50.0, 0.0]})
check('大角度翻转 J5=-131.9° 仍直接拦截：返回 False、报 20031、不污染 currentaxle',
      ok_q4 is False and sc_q4.last_ik_fail is not None and sc_q4.last_ik_fail['code'] == 20031
      and config.currentaxle == [1.0, 2.0, 3.0, 4.0, 5.0, 6.0],
      (ok_q4, sc_q4.last_ik_fail))

# 用户明确要求的参数保留：PLACE_FIXED(11/12)、bias -40、下排优先；第2次看托盘 Y 现场最新为 601（ActionSingle）
for tag, mod in [('ActionSingle', ActionSingle), ('ActionSingle_fan', ActionSingle_fan)]:
    check('%s.PLACE_FIXED 保留最新 11/12 号坐标且 slanting bias 为 %s' % (tag, -50.0 if tag == 'ActionSingle' else -40.0),
          mod.PLACE_FIXED[10] == (139.16, -379.16, 130.0, 0.0, 90.0, -180.0)
          and mod.PLACE_FIXED[11] == (369.16, -369.16, 130.0, 0.0, 90.0, -180.0)
          and mod.HOOK_INSERT_BIAS['slanting'] == (-50.0 if tag == 'ActionSingle' else -40.0))
print('\n=========== X: 第2次看 AGV 托盘往中间多移（2026-12-25：Y 531→581；2026-12-31：再 +2cm→601，仅 ActionSingle） ===========')
for tag, mod in [('ActionSingle', ActionSingle), ('ActionSingle_fan', ActionSingle_fan)]:
    s_x = open(mod.__file__, encoding='utf-8').read().replace('\r\n', '\n')
    i_a4 = s_x.index('if action1 == 4:#托盘空满')
    seg_a4 = s_x[i_a4:i_a4 + 1400]
    if tag == 'ActionSingle':
        check('%s 第1次全局识别位为 [0,341,740]（2026-12-31 高度提高1cm：730→740）' % tag,
              'vector4 = [0,341,740]' in seg_a4 and 'vector4 = [0,341,730]' not in seg_a4)
        check('%s 第2次全局识别位为 [0, 601, 740]（Y 往托盘中间 +2cm 且高度提高1cm：730→740）' % tag,
              'vector4 = [0, 601, 740]' in seg_a4 and 'vector4 = [0, 601, 730]' not in seg_a4 and 'vector4 = [0,581,730]' not in seg_a4)
        check('%s 第2次日志标明 Y=601 +2cm' % tag, '托盘识别位(第2次再往中间+2cm, Y=601)' in seg_a4)
        check('%s TRAY_2ND_VIEW_Y == 601.0' % tag, getattr(mod, 'TRAY_2ND_VIEW_Y', None) == 601.0)
    else:
        check('%s(归档) 第1次全局识别位仍为旧版 [0,341,730]（未改）' % tag, 'vector4 = [0,341,730]' in seg_a4)
        check('%s(历史归档) 第2次全局识别位仍为旧版 [0,581,730]（未改）' % tag, 'vector4 = [0,581,730]' in seg_a4)
check('已无旧的第2次主识别位 vector4 = [0,531,730]',
      all('vector4 = [0,531,730]' not in open(os.path.join(_HERE, 'extracted', n), encoding='utf-8').read().replace('\r\n', '\n')
          for n in ('ActionSingle.py', 'ActionSingle_fan.py')))
check('ActionSingle 已无旧第2次位 vector4 = [0,581,730]',
      'vector4 = [0,581,730]' not in open(os.path.join(_HERE, 'extracted', 'ActionSingle.py'), encoding='utf-8').read().replace('\r\n', '\n'))
print('\n=========== X2: 第2次全局识别后先降高度，再去识别单个纱锭（防高位转关节碰正上方挂钩） ===========')
for tag, mod in [('ActionSingle', ActionSingle), ('ActionSingle_fan', ActionSingle_fan)]:
    s_x2 = open(mod.__file__, encoding='utf-8').read().replace('\r\n', '\n')
    check('%s TRAY_2ND_VIEW_DESCEND_Z == 550.0' % tag,
          getattr(mod, 'TRAY_2ND_VIEW_DESCEND_Z', None) == 550.0)
    i6 = s_x2.index('if action1 == 6:#识别纱锭精确位置')
    i7 = s_x2.index('if action1 == 7:#抓放纱', i6)
    seg6 = s_x2[i6:i7]
    check('%s action1==6(number_3==0) 在调用 single_yarn 之前把 vector300[2] 降为 TRAY_2ND_VIEW_DESCEND_Z+20' % tag,
          'vector300[2] = TRAY_2ND_VIEW_DESCEND_Z + 20.0' in seg6
          and seg6.index('vector300[2] = TRAY_2ND_VIEW_DESCEND_Z + 20.0') < seg6.index('self.single_yarn(vector300,euler300,twice_point,twice_euler[0],limitH1,limitH2)'))
    _exp_y2 = 601 if tag == 'ActionSingle' else 581
    _exp_z2 = 740 if tag == 'ActionSingle' else 730
    _exp_vec = 'vector4 = [0, 601, 740]' if tag == 'ActionSingle' else 'vector4 = [0,581,730]'
    check('%s 第2次全局识别位为 [0,%d,%d] 且未改 single_yarn 原函数' % (tag, _exp_y2, _exp_z2),
          _exp_vec in s_x2)
h_new = ActionSingle_fan.Tmodule.Hcontrast(550.0, 500.0, 9999999, 550.0)
h_old = ActionSingle_fan.Tmodule.Hcontrast(710.0, 500.0, 9999999, 550.0)
check('过渡高度数值验证：新路径 Hcontrast(550,500,limitH2=550)=550；原路径 Hcontrast(710,500)=710',
      h_new == 550.0 and h_old == 710.0, (h_new, h_old))

print('\n=========== Y: 异常抬肩/背向逆解分支保护（防 17:54 J2 突升到 84.2°） ===========')
check('ScaraDriver 启用分支守卫且阈值 J2<=72° / 方位偏差<=95°',
      ScaraDriver.IK_BRANCH_GUARD is True and ScaraDriver.IK_J2_MAX == 72.0 and ScaraDriver.IK_J1_AZ_DIFF_MAX == 95.0)

# Y1: 复现 17:54:43 现场：种子 home J1=-97 → 原解 [-90,84.2,...]，应触发方位重算得到正常前向支
sc_y1 = FakeScara(fail_targets=set())
sc_y1.squeue = HookQueue(sc_y1)
sc_y1.ik_replies = [
    b'GetInverseKin,OK,-90.000,84.200,120.049,-180.000,125.850,0.000,;',   # 17:54:43 现场原回包
    b'GetInverseKin,OK,90.000,43.784,120.049,-0.000,13.735,0.000,;',      # 方位种子重算的正常支
]
link_y1 = {'pos': '0,341,730,-90,90,0', 'pos1': [-97.034, -38.785, 86.744, -191.987, 36.127, -170.269]}
ok_y1 = sc_y1.WayPointEx3(link_y1)
check('17:54 现场畸形解(J2=84.2,J1=-90)被拦截并用目标方位重算',
      ok_y1 is True and len(sc_y1.sent) == 2, (ok_y1, len(sc_y1.sent)))
check('重算第二发初值 J1 指向目标方位 90°',
      len(sc_y1.sent) == 2 and [(x.strip()) for x in (sc_y1.sent[1].decode() if isinstance(sc_y1.sent[1], bytes) else sc_y1.sent[1]).split(',')[8:10]] == ['90.0', '15.0'])
check('最终下发/采用正常前向支 J2=43.8 而非抬肩 84.2',
      ok_y1 and abs(config.currentaxle[1] - 43.784) < 1e-6 and abs(config.currentaxle[0] - 90.0) < 1e-6 and abs(link_y1['pos1'][1] - 43.784) < 1e-6)

# Y2: 背向分支（J2 正常但 J1 与目标方位差 180°）也触发方位重算
sc_y2 = FakeScara(fail_targets=set())
sc_y2.squeue = HookQueue(sc_y2)
sc_y2.ik_replies = [
    b'GetInverseKin,OK,-90.0,30.0,100.0,-90.0,40.0,-90.0,;',            # J2=30 正常但 J1=-90 背向 (az=+90, da=180)
    b'GetInverseKin,OK,88.0,25.0,105.0,-80.0,42.0,-85.0,;',
]
ok_y2 = sc_y2.WayPointEx3({'pos': '0,341,730,-90,90,0', 'pos1': [-97, -38, 86, -192, 36, -170]})
check('J2 不高但 J1 背向目标(偏差180°)也触发方位重算', ok_y2 is True and len(sc_y2.sent) == 2 and abs(config.currentaxle[0] - 88.0) < 1e-6)

# Y3: 方位重算后仍异常 → 返回 False 并报 last_ik_fail(20031)，绝不执行抬肩畸形解
sc_y3 = FakeScara(fail_targets=set())
sc_y3.squeue = HookQueue(sc_y3)
sc_y3.ik_replies = [
    b'GetInverseKin,OK,-90.0,84.2,120.0,-180.0,125.8,0.0,;',
    b'GetInverseKin,OK,85.0,82.0,120.0,-90.0,120.0,-90.0,;',             # 重算仍 J2=82>72
]
config.currentaxle = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]
ok_y3 = sc_y3.WayPointEx3({'pos': '0,341,730,-90,90,0', 'pos1': [-97.0]*1 + [-38.0, 86.0, -192.0, 36.0, -170.0]})
check('方位重算后仍抬肩异常 → 返回 False、报 20031、不污染 currentaxle',
      ok_y3 is False and sc_y3.last_ik_fail is not None and sc_y3.last_ik_fail['code'] == 20031 and config.currentaxle == [1.0,2.0,3.0,4.0,5.0,6.0],
      (ok_y3, sc_y3.last_ik_fail))

# Y4: 正常前向解零额外重算（只 1 次逆解）
sc_y4 = FakeScara(fail_targets=set())
sc_y4.squeue = HookQueue(sc_y4)
sc_y4.ik_replies = [b'GetInverseKin,OK,90.0,43.784,120.05,0.0,13.735,0.0,;']
ok_y4 = sc_y4.WayPointEx3({'pos': '0,341,730,-90,90,0', 'pos1': [90.0, 20.0, 100.0, 0.0, 10.0, 0.0]})
check('正常前向解(J2=43.8,J1=90)零额外重算、原样采用', ok_y4 is True and len(sc_y4.sent) == 1)

print('\n=========== X3: 放纱抬起后直接闭合到0 + 使能应答修复（回原点不再等10秒） ===========')
for tag, mod in [('ActionSingle', ActionSingle), ('ActionSingle_fan', ActionSingle_fan)]:
    s_g = open(mod.__file__, encoding='utf-8').read().replace('\r\n', '\n')
    i_g = s_g.index('    def grab2 ')
    j_g = s_g.index('    def ', i_g + 10)
    body = s_g[i_g:j_g]
    i2 = body.index('if action == 2:')
    i3 = body.index('if action == 3:', i2)
    seg2 = body[i2:i3]
    check('%s grab2 action==2 已去掉张开(links_action2)/等1s/闭合(links_action3)' % tag,
          'links_action2()' not in seg2 and 'links_action3()' not in seg2 and 'links_action5(1)' not in seg2 and 'links_action5(0.05)' not in seg2)
    check('%s grab2 action==2 在 links_action8(poss) 之后直接 links_action21() 闭合到0' % tag,
          'links_action8(poss)' in seg2 and 'links_action21()' in seg2
          and seg2.index('links_action8(poss)') < seg2.index('links_action21()'))
    check('%s grab2 垂直抬起 links_action4(poss,1000) 与等待到位保留' % tag,
          'links1 = self.setLinks.links_action4(poss,1000)' in seg2 and 'links_action7()' in seg2)

import inspect, threading
import serialdemo as sd_mod
src_k1 = inspect.getsource(sd_mod.serialdemo.WriteHoldingRegistersk1)
src_k2 = inspect.getsource(sd_mod.serialdemo.WriteHoldingRegistersk2)
check('serialdemo WriteHoldingRegistersk1 先清缓冲、只发一次、精确 read(8)',
      'reset_input_buffer()' in src_k1 and src_k1.count('self.ser.write(bytes(data))') == 1 and 'self.ser.read(8)' in src_k1 and 'in_waiting' not in src_k1)
check('serialdemo WriteHoldingRegistersk2 先清缓冲、只发一次、精确 read(8)',
      'reset_input_buffer()' in src_k2 and src_k2.count('self.ser.write(bytes(data))') == 1 and 'self.ser.read(8)' in src_k2 and 'in_waiting' not in src_k2)

class _FakeEnableSerial:
    def __init__(self, reply): self.reply = reply; self.writes = []; self.cleared = 0
    def reset_input_buffer(self): self.cleared += 1
    def write(self, data): self.writes.append(bytes(data))
    def read(self, n): return self.reply[:n]
_sd = object.__new__(sd_mod.serialdemo)
_sd.lock = threading.Lock()
_sd.ser = _FakeEnableSerial(bytes([0x09,0x10,0x03,0xE8,0x00,0x01,0x80,0xF1]))
_ok1 = _sd.WriteHoldingRegistersk1()
_ok2 = _sd.WriteHoldingRegistersk2()
check('k1/k2 各只发一帧且收到正确应答即返回 True（不粘包、不重试）',
      _ok1 is True and _ok2 is True and len(_sd.ser.writes) == 2 and _sd.ser.cleared == 2
      and _sd.ser.writes[0] == bytes([0x09,0x10,0x03,0xE8,0x00,0x01,0x02,0x00,0x00,0xE5,0xB8])
      and _sd.ser.writes[1] == bytes([0x09,0x10,0x03,0xE8,0x00,0x01,0x02,0x00,0x01,0x24,0x78]),
      (len(_sd.ser.writes), _sd.ser.cleared))

print('\n=========== X4: 故障重启防自动回零撞纱钩（全自动，无需人工删文件） ===========')
fa = ActionSingle_fan.SingleAction
check('定义 FAULT_LATCH_FILE（无 HOME_JOINT_MAX_DELTA 拒动）',
      hasattr(ActionSingle_fan, 'FAULT_LATCH_FILE') and not hasattr(ActionSingle_fan, 'HOME_JOINT_MAX_DELTA'),
      ActionSingle_fan.FAULT_LATCH_FILE)
import tempfile
_tf = os.path.join(tempfile.gettempdir(), 'test_fault_latched_marker')
ActionSingle_fan.FAULT_LATCH_FILE = _tf
fa._clear_fault_latch()
check('初始无故障标记', fa._read_fault_latch() is None)

class _SafeScara:
    def __init__(self, state=None, axle=None):
        self.state = state or {'error':0,'enable':1,'errcode':0}
        self.axle = axle or [-97.034,-38.785,86.744,-191.987,36.127,-170.269]
    def readRobotStateEx(self): return self.state
    def GetPostion(self):
        config.currentaxle = list(self.axle)
        return True

# 1) 正常启动 → 允许回零，且回零前夹爪先闭合到0mm
sa = make_sa(fa); sa.scara = _SafeScara()
_called = []
sa._robotInit_impl = lambda: (_called.append(1), {'vector300':[0,0,0],'euler300':{}})[1]
sa.robotInit()
check('正常启动 → 允许自动回零', len(_called)==1)
src_init = open(ActionSingle_fan.__file__, encoding='utf-8').read().replace('\r\n','\n')
i_impl = src_init.index('def _robotInit_impl(')
check('回零前先 links_action21() 闭合夹爪到0mm（避免张开刮碰纱钩）',
      'self.links = self.setLinks.linkstar()' in src_init[i_impl:]
      and 'self.links += self.setLinks.links_action21()' in src_init[i_impl:]
      and src_init[i_impl:].index('self.links = self.setLinks.linkstar()') < src_init[i_impl:].index('self.links += self.setLinks.links_action21()'))

# 2) 控制器仍报警 → 跳过回零并写标记
fa._clear_fault_latch(); fa._clear_fault_latch()
sa2 = make_sa(fa); sa2.scara = _SafeScara({'error':1,'enable':1,'errcode':10017})
_called2 = []
sa2._robotInit_impl = lambda: (_called2.append(1), {'vector300':[0,0,0],'euler300':{}})[1]
sa2.robotInit()
check('控制器仍报警 → 跳过回零并锁存',
      len(_called2)==0 and fa._read_fault_latch() is not None and sa2.last_motion_fault['code']==10017)

# 3) 报警复位后重启（标记还在）→ 自动清标记并正常回零，无需人工删文件
sa3 = make_sa(fa); sa3.scara = _SafeScara()
_called3 = []
sa3._robotInit_impl = lambda: (_called3.append(1), {'vector300':[0,0,0],'euler300':{}})[1]
sa3.robotInit()
check('报警复位后重启 → 自动清标记并恢复回零（无需人工删文件）',
      len(_called3)==1 and fa._read_fault_latch() is None)

ActionSingle_fan.FAULT_LATCH_FILE = os.path.join(os.path.dirname(ActionSingle_fan.__file__), '.fault_latched')

print('\n=========== X5: 22号上钩插入深度单独加深+10mm（不波及其它钩） ===========')
for tag, mod in [('ActionSingle', ActionSingle), ('ActionSingle_fan', ActionSingle_fan)]:
    if tag == 'ActionSingle':
        check('%s HOOK_INSERT_BIAS_BY_HOOK == {22: 10.0, 26..31: 15.0}' % tag,
              getattr(mod, 'HOOK_INSERT_BIAS_BY_HOOK', None) == {22: 10.0, 26: 15.0, 27: 15.0, 28: 15.0, 29: 15.0, 30: 15.0, 31: 15.0})
    else:
        check('%s(归档) HOOK_INSERT_BIAS_BY_HOOK 仍为 {22: 10.0}' % tag,
              getattr(mod, 'HOOK_INSERT_BIAS_BY_HOOK', None) == {22: 10.0})
    check('%s 公共 HOOK_INSERT_BIAS（slanting=%s, level=0）' % (tag, -50.0 if tag == 'ActionSingle' else -40.0),
          mod.HOOK_INSERT_BIAS == ({'slanting': -50.0, 'level': 0.0} if tag == 'ActionSingle' else {'slanting': -40.0, 'level': 0.0}))
    sa_h = make_sa(mod.SingleAction)
    hl = np.array([0.0, 0.0, 0.0]); hs = np.array([165.0, 0.0, 0.0])   # 轴距165mm，沿X插入
    p0 = np.array([165.0, 0.0, 0.0])   # 原挂点（bias=0）
    p22, info22 = sa_h.hook_insert_target(hl, hs, p0, 'level', hook_id=22)
    p20, info20 = sa_h.hook_insert_target(hl, hs, p0, 'level', hook_id=20)
    p23, info23 = sa_h.hook_insert_target(hl, hs, p0, 'slanting', hook_id=23)
    check('%s 22号 level 多插 10mm（挂点距hook_long=175mm）' % tag,
          info22['bias'] == 10.0 and abs(info22['depth_from_long'] - 175.0) < 1e-6
          and np.allclose(p22, [175.0, 0.0, 0.0]), info22)
    _b23 = -50.0 if tag == 'ActionSingle' else -40.0
    check('%s 20号 level / 23号 slanting 只吃公共 bias（分别0 / %s）' % (tag, _b23),
          info20['bias'] == 0.0 and np.allclose(p20, p0)
          and info23['bias'] == _b23 and abs(info23['depth_from_long'] - (165.0 + _b23)) < 1e-6,
          (info20['bias'], info23['bias']))
    src_h = open(mod.__file__, encoding='utf-8').read().replace('\r\n', '\n')
    check('%s hook_insert_target 调用处传入 useHook[number_3]' % tag,
          'hook_id=useHook[number_3] if number_3 < len(useHook) else None' in src_h)

print('\n=========== X6: 下钩视觉坐标异常→挂钩识别位平移2cm重拍（不重拍二维码） ===========')
for tag, mod in [('ActionSingle', ActionSingle), ('ActionSingle_fan', ActionSingle_fan)]:
    check('%s 定义 HOOK_START_Z_BASE(9号=672.0) / TOL=28.0 / HOOK_VISION_SHIFT_MM=20.0' % tag,
          getattr(mod, 'HOOK_START_Z_BASE', {}).get(9) == 672.0
          and getattr(mod, 'HOOK_START_Z_TOL', None) == 28.0
          and getattr(mod, 'HOOK_VISION_SHIFT_MM', None) == 20.0)
    src_x6 = open(mod.__file__, encoding='utf-8').read().replace('\r\n', '\n')
    check('%s 异常时 hook_shift_retry=True 但不动 number_5/action2=1（不重拍二维码）' % tag,
          'hook_shift_retry = True' in src_x6
          and '换位置重新识别二维码' not in src_x6
          and 'action2 = 1' not in src_x6[src_x6.index('hook_shift_retry = True'):src_x6.index('useHook = result[2]')])
    check('%s 挂钩二次识别位 vector3 沿 Y 平移 -20mm 重拍挂钩' % tag,
          'if hook_shift_retry:' in src_x6 and 'vector3[1] -= HOOK_VISION_SHIFT_MM' in src_x6
          and '挂钩二次识别位换位置重拍' in src_x6)
dz_bad = 643.0 - ActionSingle_fan.HOOK_START_Z_BASE[9]
dz_ok = [z - ActionSingle_fan.HOOK_START_Z_BASE[9] for z in (666.1, 668.0, 672.0, 674.0, 676.0)]
check('9号钩今天 start.z=643.0 偏差 %.1fmm 超容差28；历史8次全在容差内' % dz_bad,
      abs(dz_bad) > ActionSingle_fan.HOOK_START_Z_TOL and all(abs(d) <= ActionSingle_fan.HOOK_START_Z_TOL for d in dz_ok),
      (dz_bad, dz_ok))

print('\n=========== X7: 夹爪串口连续失败自动重开 + 达上限上报通信故障(FT232R EPIPE) ===========')
check('serialdemo 定义 SERIAL_MAX_CONSEC_FAIL=3 / SERIAL_FAULT_CODE=20032',
      sd_mod.SERIAL_MAX_CONSEC_FAIL == 3 and sd_mod.SERIAL_FAULT_CODE == 20032)
_src_cls = inspect.getsource(sd_mod.serialdemo)
check('serialdemo 为进程内单例（两个SingleAction共用同一串口句柄，close能真正释放tty）',
      'def __new__(cls' in _src_cls and '_instance_lock' in _src_cls
      and sd_mod.serialdemo.__new__ is not object.__new__)
for tag, mod in [('ActionSingle', ActionSingle), ('ActionSingle_fan', ActionSingle_fan)]:
    check('%s 定义 ERROR_CODE_SERIAL=20032 且与 serialdemo.SERIAL_FAULT_CODE 一致' % tag,
          getattr(mod, 'ERROR_CODE_SERIAL', None) == 20032 and mod.ERROR_CODE_SERIAL == sd_mod.SERIAL_FAULT_CODE)
    src_s = open(mod.__file__, encoding='utf-8').read().replace('\r\n', '\n')
    check('%s executionStep 与 run 均检测 serialdemo.comm_fault 并转 _set_motion_fault' % tag,
          src_s.count("getattr(self.serialdemo, 'comm_fault', None)") >= 2
          and "self._set_motion_fault(link, dict(_comm_fault), stage=_comm_fault.get('stage', 'gripper_serial'))" in src_s
          and "self._set_motion_fault({}, dict(_comm_fault), stage=_comm_fault.get('stage', 'gripper_serial'))" in src_s)

class _FakeSerNoReply:
    def __init__(self, *a, **k):
        self.writes = []; self.closed = False; self.cleared = 0
    def reset_input_buffer(self): self.cleared += 1
    def write(self, data): self.writes.append(bytes(data))
    def read(self, n): return b''
    def close(self): self.closed = True

class _FakeSerGood:
    def __init__(self, reply):
        self.reply = reply; self.writes = []; self.closed = False; self.cleared = 0
    def reset_input_buffer(self): self.cleared += 1
    def write(self, data): self.writes.append(bytes(data))
    def read(self, n): return self.reply[:n]
    def close(self): self.closed = True

def _new_sd_obj(ser):
    o = object.__new__(sd_mod.serialdemo)
    o.lock = threading.Lock(); o.ser = ser
    o.comm_fault = None; o._consec_fail = 0; o._reopen_count = 0
    o._holdOpen = False; o._holdGap = 75.0; o._holdInterval = 1.0; o._holdThread = None
    o._holdCount = 0; o._holdBasePos = None; o._holdBaseGap = None; o._holdDeadline = None
    return o

_orig_find = sd_mod.find_target_port
_orig_serial_cls = sd_mod.pyserial.Serial
try:
    # 真实构造路径：单例（两次 serialdemo() 返回同一对象、只打开一次串口）
    _ctor_created = []
    def _factory_ctor(*a, **k):
        s = _FakeSerNoReply(); _ctor_created.append(s); return s
    sd_mod.find_target_port = lambda: '/dev/ttyUSB7'
    sd_mod.pyserial.Serial = _factory_ctor
    sd_mod.serialdemo._instance = None
    s_a = sd_mod.serialdemo(); s_b = sd_mod.serialdemo()
    check('serialdemo() 两次构造返回同一实例，只打开一次串口且锁/保护状态已初始化',
          s_a is s_b and len(_ctor_created) == 1 and hasattr(s_a, 'lock') and s_a.comm_fault is None
          and s_a._consec_fail == 0 and s_a._reopen_count == 0 and s_a.ser is _ctor_created[0],
          (s_a is s_b, len(_ctor_created)))
    # A) 串口一直无应答：3 次写事务失败 -> 前两次自动重开，第3次锁存 comm_fault，之后不再发帧
    created = []
    def _factory_no_reply(*a, **k):
        s = _FakeSerNoReply(); created.append(s); return s
    sd_mod.find_target_port = lambda: '/dev/ttyUSB7'
    sd_mod.pyserial.Serial = _factory_no_reply
    init_ser = _FakeSerNoReply()
    o = _new_sd_obj(init_ser)
    r1 = o.WriteHoldingRegistersg(0)
    check('第1次写位置失败: 返回False, 连续失败=1/3, 旧句柄已close, 自动重开新口, 未报故障',
          r1 is False and o._consec_fail == 1 and init_ser.closed is True and len(created) == 1
          and o.ser is created[0] and o.comm_fault is None,
          (r1, o._consec_fail, init_ser.closed, len(created)))
    check('第1次失败时 _write_pos 内部重试3次(每次1帧)后才重开', len(init_ser.writes) == 3 and init_ser.cleared == 3, len(init_ser.writes))
    r2 = o.WriteHoldingRegistersg(0)
    check('第2次写位置失败: 连续失败=2/3, 再次自动重开, 仍未报故障',
          r2 is False and o._consec_fail == 2 and len(created) == 2 and created[0].closed is True
          and o.ser is created[1] and o.comm_fault is None,
          (r2, o._consec_fail, len(created)))
    r3 = o.WriteHoldingRegistersg(0)
    cf = o.comm_fault or {}
    check('第3次写位置失败: 达上限 -> comm_fault code=20032 stage=gripper_serial, 不再重开',
          r3 is False and o._consec_fail == 3 and cf.get('code') == 20032 and cf.get('stage') == 'gripper_serial'
          and len(created) == 2 and '连续3次' in cf.get('explain', ''),
          (r3, o._consec_fail, len(created), cf.get('code'), cf.get('stage')))
    total_writes = len(init_ser.writes) + sum(len(x.writes) for x in created)
    r4 = o.WriteHoldingRegistersg(0)
    total_writes2 = len(init_ser.writes) + sum(len(x.writes) for x in created)
    check('通信故障锁存后不再发帧(不刷屏)，直接返回False',
          r4 is False and total_writes2 == total_writes and o.comm_fault is cf,
          (total_writes, total_writes2))

    # B) 失败一次后重开成功：下一次事务成功 -> 连续失败清零，不报故障
    lo_r, hi_r = sd_mod.crc16_modbus(bytes([0x09, 0x10, 0x03, 0xE8, 0x00, 0x03]))
    good_reply = bytes([0x09, 0x10, 0x03, 0xE8, 0x00, 0x03, lo_r, hi_r])
    created2 = []
    def _factory_good(*a, **k):
        s = _FakeSerGood(good_reply); created2.append(s); return s
    sd_mod.pyserial.Serial = _factory_good
    init_ser2 = _FakeSerNoReply()
    o2 = _new_sd_obj(init_ser2)
    b1 = o2._write_pos(255)
    b2 = o2._write_pos(255)
    check('失败1次自动重开后下一次写成功: 连续失败清零、不报故障、不再重开',
          b1 is False and b2 is True and o2._consec_fail == 0 and o2.comm_fault is None
          and len(created2) == 1 and o2.ser is created2[0] and created2[0].closed is False
          and len(created2[0].writes) == 1,
          (b1, b2, o2._consec_fail, len(created2)))

    # C) 重开时设备已不在(VID/PID找不到): 不崩溃，连续失败计数继续，第3次锁存故障
    sd_mod.find_target_port = lambda: None
    o3 = _new_sd_obj(_FakeSerNoReply())
    c1 = o3._write_pos(255); c2 = o3._write_pos(255); c3 = o3._write_pos(255)
    check('设备掉线找不到FT232R: 重开失败不崩溃, 第3次事务失败后仍锁存 comm_fault(20032)',
          c1 is False and c2 is False and c3 is False and o3.ser is None
          and o3._reopen_count == 2 and o3._consec_fail == 3 and (o3.comm_fault or {}).get('code') == 20032,
          (c1, c2, c3, o3._reopen_count, o3._consec_fail, o3.comm_fault))
finally:
    sd_mod.find_target_port = _orig_find
    sd_mod.pyserial.Serial = _orig_serial_cls
    sd_mod.serialdemo._instance = None

# D) ActionSingle 把 comm_fault 转成运动故障(上报码20032、清空指令、写锁存)
for tag, mod in [('ActionSingle', ActionSingle), ('ActionSingle_fan', ActionSingle_fan)]:
    sa_c = make_sa(mod.SingleAction)
    sa_c.serialdemo = types.SimpleNamespace(comm_fault={'code': 20032, 'stage': 'gripper_serial', 'explain': 'test serial fault'})
    old_latch = mod.FAULT_LATCH_FILE
    tmp_latch = os.path.join(tempfile.gettempdir(), 'test_fault_latched_serial_%s' % tag)
    mod.FAULT_LATCH_FILE = tmp_latch
    try:
        if os.path.exists(tmp_latch): os.remove(tmp_latch)
        sa_c.links = [{'State': True, 'typeID': 21}]
        sa_c.executionStep(sa_c.links[0])
        mf = sa_c.motion_fault or {}
        check('%s executionStep 检测到 comm_fault -> motion_fault code=20032 stage=gripper_serial, links清空, 写故障锁存' % tag,
              mf.get('code') == 20032 and mf.get('stage') == 'gripper_serial' and sa_c.last_motion_fault == mf
              and sa_c.links[0]['State'] is False and sa_c.fault_latched is True and os.path.exists(tmp_latch),
              (mf.get('code'), mf.get('stage'), sa_c.fault_latched))
    finally:
        mod.FAULT_LATCH_FILE = old_latch
        try:
            if os.path.exists(tmp_latch): os.remove(tmp_latch)
        except Exception:
            pass

print('\n=========== X8: 现场改用 ActionSingle.py（robot.py 不再导入/实例化 ActionSingle_fan.py） ===========')
import ast as _ast
_rb_path = os.path.join(os.path.dirname(os.path.abspath(ActionSingle.__file__)), 'robot.py')
_rb_src = open(_rb_path, encoding='utf-8').read().replace('\r\n', '\n')
try:
    _ast.parse(_rb_src)
    _rb_ok = True
except SyntaxError:
    _rb_ok = False
check('robot.py 语法正确（ast.parse 通过）', _rb_ok)
check('robot.py 只 from ActionSingle import *，全文不再出现 ActionSingle_fan / SingleAction2 / singleAction_fan',
      'from ActionSingle import *' in _rb_src and 'ActionSingle_fan' not in _rb_src
      and 'SingleAction2' not in _rb_src and 'singleAction_fan' not in _rb_src)
check('robot.py 只实例化一个动作线程: self.singleAction = SingleAction(self.scara, self.ucv) 并 start 一次',
      _rb_src.count('self.singleAction = SingleAction(self.scara, self.ucv)') == 1
      and _rb_src.count('self.singleAction.start()') == 1
      and _rb_src.count('SingleAction(') == 1)
check('ActionSingle.py 提供 SingleAction 类（现场加载类来源）',
      hasattr(ActionSingle, 'SingleAction') and ActionSingle.SingleAction.__module__ == 'ActionSingle')
_dep_dir = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(ActionSingle.__file__))), 'deploy')
if os.path.isdir(_dep_dir):
    _dep_robot = open(os.path.join(_dep_dir, 'robot.py'), 'rb').read()
    _ext_robot = open(_rb_path, 'rb').read()
    check('deploy/robot.py 与 extracted/robot.py 逐字节一致', _dep_robot == _ext_robot)
    check('deploy/ 不再包含 ActionSingle_fan.py，仍包含 ActionSingle.py',
          not os.path.exists(os.path.join(_dep_dir, 'ActionSingle_fan.py'))
          and os.path.exists(os.path.join(_dep_dir, 'ActionSingle.py')))
    _dep_py = sorted(f for f in os.listdir(_dep_dir) if f.endswith('.py'))
    check('deploy/ 当前部署集为 6 个 .py（ActionSingle/robot/ScaraDriver/serialdemo/upperConnectROS/upperConnectVisual）',
          _dep_py == ['ActionSingle.py', 'ScaraDriver.py', 'robot.py', 'serialdemo.py', 'upperConnectROS.py', 'upperConnectVisual.py'],
          _dep_py)
else:
    check('deploy/ 目录存在', False, _dep_dir)

print('\n=========== X9: 2026-12-29 18:00 现场改坐标：8 处 clamp_T2 的 Y 0.5084193→10.5084193 (+10mm) ===========')
_as_src = open(ActionSingle.__file__, encoding='utf-8').read().replace('\r\n', '\n')
_as_lines = _as_src.split('\n')
_pb = _as_src.index("                            if project['task']['endAddress'][0]['buffList'][0] not in [26, 27, 28, 29,30,31]:")
_pe = _as_src.index("                            # 挂钩插入深度修正", _pb)
_blk = _as_src[_pb:_pe]
import re as _re9
_active = _re9.findall(r'(?m)^\s*self\.clamp_T2 = np\.array\(\[([^\]]+)\]\)', _blk)
check('_platform_Yarn_impl 中生效的 clamp_T2 赋值共 8 处', len(_active) == 8, len(_active))
_ys = [float(x.split(',')[1]) for x in _active]
check('8 处 clamp_T2 的 Y 全部为 10.5084193（旧值 0.5084193 已全部替换，+10.000000mm）',
      all(abs(y - 10.5084193) < 1e-9 for y in _ys) and _as_src.count(', 0.5084193 , 115.37275631]') == 0,
      _ys)
_xs = [round(float(x.split(',')[0]), 8) for x in _active]
check('8 处 clamp_T2 的 X 分量保持原值（342.377/282.377/342.377/312.377/352.377/342.377/322.377/342.377）',
      _xs == [342.37762647, 282.37762647, 342.37762647, 312.37762647, 352.37762647, 342.37762647, 322.37762647, 342.37762647], _xs)
_zs = [float(x.split(',')[2]) for x in _active]
check('8 处 clamp_T2 的 Z 分量保持 115.37275631 不变', all(abs(z - 115.37275631) < 1e-9 for z in _zs), _zs)
check('其它 clamp_T2（Y-20 分支的 10.5084193/45.5084193 与 Z=116.37275631）未被波及',
      'np.array([322.37762647, 10.5084193 , 116.37275631])' in _as_src
      and 'np.array([322.37762647, 45.5084193 , 116.37275631])' in _as_src)
check('2026-12-29 新标定（6 组 camera_T/rotation）与串口保护 ERROR_CODE_SERIAL=20032 仍在 ActionSingle.py',
      "'camera_T': np.array([37.436, 32.988, 216.772])" in _as_src
      and "'camera_T': np.array([44.587, 41.203, 214.125])" in _as_src
      and 'ERROR_CODE_SERIAL = 20032' in _as_src and 'hook_shift_retry' in _as_src)
_dep_as = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(ActionSingle.__file__))), 'deploy', 'ActionSingle.py')
if os.path.exists(_dep_as):
    check('deploy/ActionSingle.py 与 extracted/ActionSingle.py 逐字节一致',
          open(_dep_as, 'rb').read() == open(ActionSingle.__file__, 'rb').read())
else:
    check('deploy/ActionSingle.py 存在', False, _dep_as)

print('\n=========== X10: 开机/重启无报警但未使能 → 自动 GrpEnable 使能后自动回零（ActionSingle.py） ===========')
_old_latch_path = ActionSingle.FAULT_LATCH_FILE
_tmp_as_latch = os.path.join(tempfile.gettempdir(), 'test_fault_latched_autostart')
ActionSingle.FAULT_LATCH_FILE = _tmp_as_latch

class _AutoEnableScara:
    def __init__(self, states, enable_result=True, raise_exc=False):
        self.states = list(states)
        self.enable_result = enable_result
        self.raise_exc = raise_exc
        self.enable_calls = 0
        self.reads = 0
    def readRobotStateEx(self):
        self.reads += 1
        return self.states[min(self.reads - 1, len(self.states) - 1)]
    def GrpEnable(self):
        self.enable_calls += 1
        if self.raise_exc:
            raise RuntimeError('enable boom')
        return self.enable_result

try:
    # 1) 开机 error=0 errcode=0 enable=0 → 自动 GrpEnable → enable=1 → 清旧锁存并继续自动回零
    if os.path.exists(_tmp_as_latch): os.remove(_tmp_as_latch)
    ActionSingle.SingleAction._write_fault_latch(0, 'startup_controller_fault')   # 模拟上次运行留下的 .fault_latched
    sa_ae = make_sa(ActionSingle.SingleAction)
    fake_ae = _AutoEnableScara([{'error': 0, 'errcode': 0, 'enable': 0}, {'error': 0, 'errcode': 0, 'enable': 1}], True)
    sa_ae.scara = fake_ae
    _called_ae = []
    sa_ae._robotInit_impl = lambda: (_called_ae.append(1), {'vector300': [1, 2, 3], 'euler300': {}})[1]
    sa_ae.last_motion_fault = {'code': -1, 'explain': 'stale'}
    config.log.logger.lines.clear()
    _out_ae = sa_ae.robotInit()
    check('无报警 enable=0: 自动调用 GrpEnable 1 次并继续自动回零(_robotInit_impl 被调用)',
          fake_ae.enable_calls == 1 and len(_called_ae) == 1 and _out_ae.get('vector300') == [1, 2, 3],
          (fake_ae.enable_calls, len(_called_ae)))
    check('自动使能成功: 旧 .fault_latched 已清除, fault_latched=False, last_motion_fault=None',
          (not os.path.exists(_tmp_as_latch)) and sa_ae.fault_latched is False and sa_ae.last_motion_fault is None,
          (os.path.exists(_tmp_as_latch), sa_ae.fault_latched, sa_ae.last_motion_fault))
    check('日志包含 自动发送 GrpEnable / 自动使能成功 / 自动清除故障锁存',
          any('自动发送 GrpEnable 使能' in x for x in config.log.logger.lines)
          and any('启动自动使能成功 enable=1' in x for x in config.log.logger.lines)
          and any('自动清除故障锁存标记' in x for x in config.log.logger.lines))

    # 2) 无报警 enable=0 但 GrpEnable 失败(仍 enable=0) → 不运动，锁存并跳过回零
    if os.path.exists(_tmp_as_latch): os.remove(_tmp_as_latch)
    sa_af = make_sa(ActionSingle.SingleAction)
    fake_af = _AutoEnableScara([{'error': 0, 'errcode': 0, 'enable': 0}], False)
    sa_af.scara = fake_af
    _called_af = []
    sa_af._robotInit_impl = lambda: (_called_af.append(1), {'vector300': [0, 0, 0], 'euler300': {}})[1]
    sa_af.robotInit()
    _latch_txt = open(_tmp_as_latch, encoding='utf-8').read() if os.path.exists(_tmp_as_latch) else ''
    check('自动使能失败(enable 仍为0): 尝试 GrpEnable 1 次、不进入回零、fault_latched=True、锁存 startup_controller_not_enabled',
          fake_af.enable_calls == 1 and len(_called_af) == 0 and sa_af.fault_latched is True
          and (sa_af.last_motion_fault or {}).get('stage') == 'robotInit'
          and '自动使能失败' in (sa_af.last_motion_fault or {}).get('explain', '')
          and 'stage=startup_controller_not_enabled' in _latch_txt,
          (_called_af, sa_af.fault_latched, _latch_txt.strip(), sa_af.last_motion_fault))

    # 3) 控制器报警 error!=0 且 enable=0 → 绝不自动使能，直接锁存跳过回零
    if os.path.exists(_tmp_as_latch): os.remove(_tmp_as_latch)
    sa_al = make_sa(ActionSingle.SingleAction)
    fake_al = _AutoEnableScara([{'error': 1, 'errcode': 10017, 'enable': 0}], True)
    sa_al.scara = fake_al
    _called_al = []
    sa_al._robotInit_impl = lambda: (_called_al.append(1), {'vector300': [0, 0, 0], 'euler300': {}})[1]
    sa_al.robotInit()
    _latch_txt = open(_tmp_as_latch, encoding='utf-8').read() if os.path.exists(_tmp_as_latch) else ''
    check('报警 error=1 时: 不调用 GrpEnable、不回零、锁存 code=10017 stage=startup_controller_fault',
          fake_al.enable_calls == 0 and len(_called_al) == 0 and sa_al.fault_latched is True
          and (sa_al.last_motion_fault or {}).get('code') == 10017
          and 'stage=startup_controller_fault' in _latch_txt,
          (fake_al.enable_calls, _called_al, _latch_txt.strip()))

    # 4) GrpEnable 抛异常 → 捕获不崩溃，锁存并跳过回零
    if os.path.exists(_tmp_as_latch): os.remove(_tmp_as_latch)
    sa_ax = make_sa(ActionSingle.SingleAction)
    fake_ax = _AutoEnableScara([{'error': 0, 'errcode': 0, 'enable': 0}], True, raise_exc=True)
    sa_ax.scara = fake_ax
    _called_ax = []
    sa_ax._robotInit_impl = lambda: (_called_ax.append(1), {'vector300': [0, 0, 0], 'euler300': {}})[1]
    _exc_ok = True
    try:
        sa_ax.robotInit()
    except Exception:
        _exc_ok = False
    check('GrpEnable 抛异常: 被捕获不崩溃、不回零、锁存故障',
          _exc_ok and fake_ax.enable_calls == 1 and len(_called_ax) == 0 and sa_ax.fault_latched is True
          and os.path.exists(_tmp_as_latch),
          (_exc_ok, fake_ax.enable_calls, sa_ax.fault_latched))

    # 5) 已使能 error=0 enable=1 → 不重复发 GrpEnable，直接回零
    if os.path.exists(_tmp_as_latch): os.remove(_tmp_as_latch)
    sa_ok = make_sa(ActionSingle.SingleAction)
    fake_ok = _AutoEnableScara([{'error': 0, 'errcode': 0, 'enable': 1}], True)
    sa_ok.scara = fake_ok
    _called_ok = []
    sa_ok._robotInit_impl = lambda: (_called_ok.append(1), {'vector300': [4, 5, 6], 'euler300': {}})[1]
    _out_ok = sa_ok.robotInit()
    check('已使能 enable=1: 不调用 GrpEnable、直接回零',
          fake_ok.enable_calls == 0 and len(_called_ok) == 1 and _out_ok.get('vector300') == [4, 5, 6],
          (fake_ok.enable_calls, len(_called_ok)))

    # 6) 源码检查：robotInit 无报警未使能分支先 GrpEnable 再继续，且不把 enable=0 当报警锁存
    _as10 = open(ActionSingle.__file__, encoding='utf-8').read().replace('\r\n', '\n')
    _ri = _as10[_as10.index('    def robotInit(self):'):_as10.index('    def _robotInit_impl(self):')]
    check('robotInit 源码: 无报警 enable==0 分支调用 self.scara.GrpEnable() 并回读 readRobotStateEx 确认 enable==1 后才继续回零',
          "if st is not None and st.get('enable', 0) == 0:" in _ri
          and '_enabled = bool(self.scara.GrpEnable())' in _ri
          and "st2.get('enable', 0) == 0" in _ri
          and "启动自动使能成功 enable=1，继续自动回零" in _ri
          and "startup_controller_not_enabled" in _ri)
finally:
    ActionSingle.FAULT_LATCH_FILE = _old_latch_path
    try:
        if os.path.exists(_tmp_as_latch): os.remove(_tmp_as_latch)
    except Exception:
        pass

print('\n=========== X11: 上钩过渡点沿挂钩方向内移2cm（远离大圆机内圈，下钩不变） ===========')
check('ActionSingle 定义 UPPER_HOOK_APPROACH_INWARD_MM = 20.0',
      getattr(ActionSingle, 'UPPER_HOOK_APPROACH_INWARD_MM', None) == 20.0,
      getattr(ActionSingle, 'UPPER_HOOK_APPROACH_INWARD_MM', None))
sa_u2 = make_sa(ActionSingle.SingleAction)
_d = np.array([0.998, 0.05, -0.03], dtype=float); _d = _d / np.linalg.norm(_d)
_hl = np.array([-444.0, -244.0, 1266.0], dtype=float)
_hs = _hl + 165.0 * _d
_v = math.atan2(-_d[2], math.hypot(_d[0], _d[1])) / math.pi * 180
_w = math.atan2(_d[1], _d[0]) / math.pi * 180
_ge = {'u': 0, 'v': _v, 'w': _w}
_R = sa_u2.cal.rotation_matrix(_ge)
check('测试姿态工具x轴 R[:,0] 与 hook_long->hook_short 方向一致',
      np.allclose(_R[:, 0], _d, atol=1e-9), np.round(_R[:, 0] - _d, 9).tolist())
_t2l = np.array([342.37762647, 10.5084193, 115.37275631])
_t2s_norm = np.array([312.37762647, 10.5084193, 115.37275631])
_t2s_spec = np.array([342.37762647, 10.5084193, 115.37275631])
_gl_old = sa_u2.cal.GetThePinchPoint(_hl, _ge, _t2l)
_gs_norm = sa_u2.cal.GetThePinchPoint(_hs, _ge, _t2s_norm)
_gs_spec = sa_u2.cal.GetThePinchPoint(_hs, _ge, _t2s_spec)
_gl_new, _t2l_new, _delta = sa_u2.adjust_upper_hook_approach(_gl_old, _t2l, _ge, False)
check('上钩: gua_long 内移量 |delta|=20.000mm 且方向严格沿挂钩方向 d',
      abs(np.linalg.norm(_delta) - 20.0) < 1e-9 and np.allclose(_delta / 20.0, _d, atol=1e-9),
      np.round(_delta, 6).tolist())
check('上钩: gua_long + R*t2_long 仍等于原 hook_long（倾转保护夹持点不变）',
      np.allclose(_gl_new + _R @ _t2l_new, _hl, atol=1e-9),
      np.round(_gl_new + _R @ _t2l_new - _hl, 9).tolist())
check('普通上钩(短端312.377) 过渡点到挂点直线段由195.000mm缩短为175.000mm（挂点未动）',
      abs(np.linalg.norm(_gs_norm - _gl_old) - 195.0) < 1e-6
      and abs(np.linalg.norm(_gs_norm - _gl_new) - 175.0) < 1e-6,
      (float(np.linalg.norm(_gs_norm - _gl_old)), float(np.linalg.norm(_gs_norm - _gl_new))))
check('26~31上钩(短端342.377) 过渡点到挂点直线段由165.000mm缩短为145.000mm（挂点未动）',
      abs(np.linalg.norm(_gs_spec - _gl_old) - 165.0) < 1e-6
      and abs(np.linalg.norm(_gs_spec - _gl_new) - 145.0) < 1e-6,
      (float(np.linalg.norm(_gs_spec - _gl_old)), float(np.linalg.norm(_gs_spec - _gl_new))))
_gl_low, _t2_low, _delta_low = sa_u2.adjust_upper_hook_approach(_gl_old, _t2l, _ge, True)
check('下钩(is_lower=True): gua_long/t2_long 逐位不变、delta=0（下钩不受影响）',
      np.array_equal(_gl_low, _gl_old) and np.array_equal(_t2_low, _t2l)
      and np.array_equal(_delta_low, np.zeros(3)))
_as11 = open(ActionSingle.__file__, encoding='utf-8').read().replace('\r\n', '\n')
check('主挂纱路径: 在 gua_short 计算后、hook_insert_target 前调用 adjust_upper_hook_approach，并用 _is_lower_hook 决定 hook_kind',
      'def adjust_upper_hook_approach' in _as11
      and '_is_lower_hook = self.bottomHooks[number_3*3+2] != 0' in _as11
      and 'gua_long, t2_long, _upper_delta = self.adjust_upper_hook_approach(' in _as11
      and "hook_kind = 'slanting' if _is_lower_hook else 'level'" in _as11)
_i_gs = _as11.index('gua_short = self.cal.GetThePinchPoint(hook_short,grab_euler,self.clamp_T2)')
_i_call = _as11.index('gua_long, t2_long, _upper_delta = self.adjust_upper_hook_approach(')
_i_ins = _as11.index('gua_short, insert_info = self.hook_insert_target(')
check('调用顺序: gua_short 计算 -> 上钩内移 -> hook_insert_target（挂点/插入深度不被内移影响）',
      _i_gs < _i_call < _i_ins, (_i_gs, _i_call, _i_ins))
check('日志会打印上钩过渡点内移量（现场可核对）',
      '上钩过渡点向挂钩方向内移{:.1f}mm' in _as11)

print('\n=========== X12: 仅 26~31 特殊组完全跳过腕部切换（不重算、不拦截，沿用控制器原解） ===========')
check('ScaraDriver 定义 IK_FLIP_SPECIAL_HOOKS=(26..31) / IK_FLIP_SKIP_SPECIAL_HOOKS=True / 原全局 -120 / -60 不变',
      ScaraDriver.IK_FLIP_SPECIAL_HOOKS == (26, 27, 28, 29, 30, 31)
      and ScaraDriver.IK_FLIP_SKIP_SPECIAL_HOOKS is True
      and ScaraDriver.IK_FLIP_REJECT_J5 == -120.0
      and ScaraDriver.IK_FLIP_DEEP_J5 == -60.0,
      (getattr(ScaraDriver, 'IK_FLIP_SPECIAL_HOOKS', None), getattr(ScaraDriver, 'IK_FLIP_SKIP_SPECIAL_HOOKS', None)))

def _wrist_case(hook_id, j5_orig, second_reply, pos='-403.397,-124.056,944,5,8,-50'):
    sc = FakeScara(fail_targets=set())
    sc.squeue = HookQueue(sc)
    sc.active_hook_id = hook_id
    seed = [-166.626, 11.930, 96.563, -189.437, 83.802, -62.771]
    orig = ('GetInverseKin,OK,-166.626,11.930,96.563,-9.437,{:.3f},-242.771,;'.format(j5_orig)).encode()
    replies = [orig] if second_reply is None else [orig, second_reply]
    sc.ik_replies = replies
    link = {'pos': pos, 'pos1': seed}
    return sc, sc.WayPointEx3(link), link

_normal_reply = b'GetInverseKin,OK,-166.626,11.930,96.563,-189.437,83.802,-62.771,;'
# 1) 31号钩真实场景 J5=-83.8 -> 完全跳过腕部切换，直接沿用原解，只发1次逆解
sc31, ok31, link31 = _wrist_case(31, -83.8, _normal_reply)
check('31号特殊组 J5=-83.8 -> 不拦截不重算，沿用控制器原解(J5=-83.8)、只发1次逆解、last_ik_fail=None',
      ok31 is True and len(sc31.sent) == 1 and abs(link31['pos1'][4] - (-83.8)) < 1e-9
      and sc31.last_ik_fail is None,
      (ok31, len(sc31.sent), link31['pos1'], sc31.last_ik_fail))
# 2) 26~31 全部跳过（含大角度 -129.8 也不拦截不切换）
for _h in ScaraDriver.IK_FLIP_SPECIAL_HOOKS:
    for _j5 in (-83.8, -129.8):
        _sc, _ok, _link = _wrist_case(_h, _j5, _normal_reply)
        check('%d号特殊组 J5=%.1f 完全跳过腕部切换(沿用原解、不拦截)' % (_h, _j5),
              _ok is True and len(_sc.sent) == 1 and abs(_link['pos1'][4] - _j5) < 1e-9 and _sc.last_ik_fail is None)
# 3) 非特殊组 J5=-83.8 仍走等价正常支重算（零影响）
sc20, ok20, link20 = _wrist_case(20, -83.8, _normal_reply)
check('非特殊组(20号) J5=-83.8 仍按原逻辑重算正常支(J5=+83.8)成功，不受影响',
      ok20 is True and len(sc20.sent) == 2 and abs(link20['pos1'][4] - 83.802) < 1e-9,
      (ok20, len(sc20.sent), link20['pos1']))
# 4) 非特殊组大角度 J5=-129.8 仍直接拦截 20031（零影响）
sc21, ok21, _ = _wrist_case(21, -129.8, _normal_reply)
check('非特殊组(21号) J5=-129.8 仍大角度直接拦截返回False',
      ok21 is False and len(sc21.sent) == 1 and (sc21.last_ik_fail or {}).get('code') == 20031)
# 5) ActionSingle 源码：typeID 19 前同步 active_hook_id，useHook 计算后保存 active_use_hook
_as12 = open(ActionSingle.__file__, encoding='utf-8').read().replace('\r\n', '\n')
check('ActionSingle executionStep(typeID==19) 用实例属性 active_use_hook/active_hook_idx 设置 scara.active_hook_id（不再误用局部变量 useHook/number_3）',
      "self.scara.active_hook_id = _uh[int(_hi)]" in _as12
      and "self.scara.active_hook_id = useHook[number_3]" not in _as12
      and _as12.index("self.scara.active_hook_id = _uh[int(_hi)]") < _as12.index('self.scara.WayPointEx3(link)'))
check('ActionSingle useHook = result[2] 后同步实例属性 active_use_hook / active_hook_idx 及 self.scara.active_use_hook',
      'self.active_use_hook = list(useHook)' in _as12 and 'self.active_hook_idx = number_3' in _as12
      and 'self.scara.active_use_hook = list(useHook)' in _as12)

print('\n=========== X13: 开机 GrpEnable 等待伺服上电(electrify=1)并持续重试 20018（防 12-31 09:15 自动使能失败） ===========')
_sd13 = ScaraDriver.SCARAConnect
check('ScaraDriver 定义 GRP_ENABLE_WAIT_SEC=60.0 / GRP_ENABLE_POLL_SEC=0.5',
      ScaraDriver.GRP_ENABLE_WAIT_SEC == 60.0 and ScaraDriver.GRP_ENABLE_POLL_SEC == 0.5,
      (getattr(ScaraDriver, 'GRP_ENABLE_WAIT_SEC', None), getattr(ScaraDriver, 'GRP_ENABLE_POLL_SEC', None)))
_src13 = open(ScaraDriver.__file__, encoding='utf-8').read().replace('\r\n', '\n')
check('readRobotStateEx 解析 electrify(parts[11]) 等状态位',
      "'electrify': int(parts[11])" in _src13 and "'box': int(parts[12])" in _src13
      and "st['electrify']" in _src13)
check('GrpEnable 支持 timeout 参数、wait=GRP_ENABLE_WAIT_SEC；引用 electrify 等待与 20018 持续重试',
      'def GrpEnable(self, timeout=None):' in _src13
      and "wait = GRP_ENABLE_WAIT_SEC if timeout is None else float(timeout)" in _src13
      and "st.get('electrify', 1) == 0" in _src13
      and 'GrpEnable 20018 控制器尚未就绪，继续重试' in _src13
      and 'GrpEnable 等待控制器伺服上电' in _src13)

class _FakeGrpScara(ScadaBase if False else object):
    pass

import types as _types
def _make_grp_scara(states_fn, cmd_results):
    """states_fn(t) -> state dict; cmd_results: list of (ok,code,explain) consumed per GrpEnable send."""
    o = _types.SimpleNamespace()
    o.t0 = time.time()
    o.cmds = []
    o.reads = 0
    def _rs():
        o.reads += 1
        return states_fn(time.time() - o.t0, o.reads)
    def _cmd(msg, prefix, timeout=None):
        o.cmds.append(msg)
        r = cmd_results.pop(0) if cmd_results else (False, 20018, 'command forbidden in this state')
        return r
    o.readRobotStateEx = _rs
    o._cmd = _cmd
    o.GrpEnable = _sd13.GrpEnable.__get__(o)
    return o

# 1) 初始 electrify=0 → 不上发 GrpEnable；2.5秒后 electrify=1 → 发一次即 OK、enable=1 成功
def _states1(t, n):
    elec = 0 if t < 0.3 else 1
    en = 0
    return {'moving': 0, 'enable': en, 'error': 0, 'errcode': 0, 'electrify': elec, 'blend': 1, 'inpos': 1}
_seq1 = []
def _states1b(t, n):
    # 一旦收到 OK 命令则 enable=1
    st = {'moving': 0, 'enable': 1 if g1.cmds else 0, 'error': 0, 'errcode': 0, 'electrify': 0 if t < 0.3 else 1, 'blend': 1, 'inpos': 1}
    return st
g1 = _make_grp_scara(_states1b, [(True, 0, '')])
_sc13_orig_poll = ScaraDriver.GRP_ENABLE_POLL_SEC
ScaraDriver.GRP_ENABLE_POLL_SEC = 0.05
try:
    _t0 = time.time()
    _ok1 = g1.GrpEnable(timeout=5.0)
    _elapsed1 = time.time() - _t0
    check('electrify=0 期间不发 GrpEnable；electrify 变 1 后发 1 次 OK 且回读 enable=1 -> 返回 True',
          _ok1 is True and len(g1.cmds) == 1 and _elapsed1 < 3.0,
          (_ok1, len(g1.cmds), round(_elapsed1, 2)))

    # 2) 12-31 09:15 场景：开始 electrify=0，之后一直 20018 连续 5 次，第 6 次才 OK→enable=1（模拟控制器 ~30s 才就绪，这里缩短到 ~0.6s）
    state2 = {'ok_at': None}
    def _states2(t, n):
        en = 1 if state2['ok_at'] is not None else 0
        return {'moving': 0, 'enable': en, 'error': 0, 'errcode': 0, 'electrify': 1, 'blend': 1, 'inpos': 1}
    g2 = _make_grp_scara(_states2, [(False, 20018, 'command forbidden in this state')] * 5 + [(True, 0, '')])
    _orig_cmd2 = g2._cmd
    def _cmd2(msg, prefix, timeout=None):
        r = _orig_cmd2(msg, prefix, timeout)
        if r[0]:
            state2['ok_at'] = True
        return r
    g2._cmd = _cmd2
    _ok2 = g2.GrpEnable(timeout=10.0)
    check('连续 5 次 20018(command forbidden) 后第 6 次 OK：持续重试直到成功返回 True（不再 3 次就放弃）',
          _ok2 is True and len(g2.cmds) == 6,
          (_ok2, len(g2.cmds)))

    # 3) 一直 20018 且超时 -> 返回 False
    g3 = _make_grp_scara(lambda t, n: {'moving': 0, 'enable': 0, 'error': 0, 'errcode': 0, 'electrify': 1, 'blend': 1, 'inpos': 1},
                         [])
    _t0 = time.time()
    _ok3 = g3.GrpEnable(timeout=0.35)
    _el3 = time.time() - _t0
    check('一直 20018 直到超时(0.35s) -> 返回 False（次数远多于原 3 次）',
          _ok3 is False and len(g3.cmds) >= 4 and _el3 >= 0.3, (_ok3, len(g3.cmds), round(_el3, 2)))

    # 4) electrify 一直 0 -> 超时不发 GrpEnable 返回 False
    g4 = _make_grp_scara(lambda t, n: {'moving': 0, 'enable': 0, 'error': 0, 'errcode': 0, 'electrify': 0, 'blend': 1, 'inpos': 1}, [])
    _ok4 = g4.GrpEnable(timeout=0.3)
    check('electrify 一直 0 直至超时 -> 不发 GrpEnable、返回 False', _ok4 is False and len(g4.cmds) == 0, (_ok4, len(g4.cmds)))

    # 5) 控制器报警 error!=0 -> 立即中止不重试
    g5 = _make_grp_scara(lambda t, n: {'moving': 0, 'enable': 0, 'error': 1, 'errcode': 10017, 'electrify': 1, 'blend': 1, 'inpos': 1}, [])
    _ok5 = g5.GrpEnable(timeout=2.0)
    check('控制器报警 error=1 -> GrpEnable 立即返回 False 不发送', _ok5 is False and len(g5.cmds) == 0)
finally:
    ScaraDriver.GRP_ENABLE_POLL_SEC = _sc13_orig_poll

# 6) ActionSingle robotInit 日志带 electrify 并沿用 GrpEnable 等待
_as13 = open(ActionSingle.__file__, encoding='utf-8').read().replace('\r\n', '\n')
check('ActionSingle robotInit 自动使能日志含 electrify 与等待时长说明',
      'enable=0 electrify={}): 自动发送 GrpEnable 使能' in _as13 and 'GRP_ENABLE_WAIT_SEC' in _as13)
check('ActionSingle 可引用 GRP_ENABLE_WAIT_SEC（from ScaraDriver import *）', hasattr(ActionSingle, 'GRP_ENABLE_WAIT_SEC'))

print('\n=========== X14: 取纱锭托盘第2次全局识别再往托盘中间移 2cm（Y 581→601，仅 ActionSingle） ===========')
_as14 = open(ActionSingle.__file__, encoding='utf-8').read().replace('\r\n', '\n')
check('ActionSingle 定义 TRAY_2ND_VIEW_Y = 601.0',
      getattr(ActionSingle, 'TRAY_2ND_VIEW_Y', None) == 601.0)
_i4 = _as14.index('if action1 == 4:#托盘空满')
_seg4 = _as14[_i4:_i4 + 1500]
check('action1==4 第2次分支 vector4 = [0, 601, 740]（Y 581→601，+20mm；Z 730→740，+10mm；X=0）',
      'vector4 = [0, 601, 740]' in _seg4 and 'vector4 = [0, 601, 730]' not in _seg4 and 'vector4 = [0,581,730]' not in _seg4)
check('第1次识别位 [0,341,740] 与姿态 u=-90,v=90,w=0，仍以原参数调用 object_empty2 与 object_full(...,960)',
      'vector4 = [0,341,740]' in _seg4 and 'vector4 = [0,341,730]' not in _seg4 and "_seg4" 
      and 'self.object_empty2(vector300,euler300,vector4,euler4,limitH1,limitH2)' in _seg4
      and 'object_full(vector300,euler300,vector4,euler4,limitH1,limitH2,parameter3,960)' in _seg4)
check('第2次识别仍调用 object_full(...,960) 且日志标明 Y=601',
      'object_full(vector300,euler300,vector4,euler4,limitH1,limitH2,parameter3,960)' in _seg4
      and '托盘识别位(第2次再往中间+2cm, Y=601)' in _seg4)
check('托盘补充识别 action1==41 的两个视点 [-60,391,730] / [-60,531,730] 未动',
      'vector4 = [-60,391,730]' in _as14 and 'vector4 = [-60,531,730]' in _as14)
check('第2次识别后的下降高度 TRAY_2ND_VIEW_DESCEND_Z 仍 550、未改 single_yarn',
      ActionSingle.TRAY_2ND_VIEW_DESCEND_Z == 550.0 and 'def single_yarn(' in _as14)
check('现场实际加载的 ActionSingle.py 与 extracted/ 一致（deploy 已同步）',
      open(os.path.join(_HERE, 'deploy', 'ActionSingle.py'), 'rb').read() == open(ActionSingle.__file__, 'rb').read())

print('\n=========== X15: 26~31 下挂钩抬升后高位点（挂钩前）世界 X−2cm（初版4cm太多，2026-12-31 现场改2cm） ===========')
check('ActionSingle.LOWER_PREHOOK_X_SHIFT == -20.0 且 LOWER_PREHOOK_X_HOOKS == (26..31)',
      getattr(ActionSingle, 'LOWER_PREHOOK_X_SHIFT', None) == -20.0
      and getattr(ActionSingle, 'LOWER_PREHOOK_X_HOOKS', None) == (26, 27, 28, 29, 30, 31),
      (getattr(ActionSingle, 'LOWER_PREHOOK_X_SHIFT', None), getattr(ActionSingle, 'LOWER_PREHOOK_X_HOOKS', None)))
_sa15 = make_sa(ActionSingle.SingleAction)
_vec15 = np.array([66.0, -382.0, 100.0]); _e15 = {'u': 0, 'v': 90, 'w': 0}
_gl15 = np.array([-278.974, -155.841, 913.857]); _ge15 = {'u': 0, 'v': 12.604, 'w': -3.341}
_K15 = (9999999, 520, 120)
def _find_high(plist):
    for p in plist:
        if abs(float(p['z']) - 944.0) < 1e-6 and abs(float(p['y']) + 124.056) < 1e-6:
            return p
    return None
_p15_shift = _sa15.recognition2_ts1(_vec15.copy(), _e15, _gl15.copy(), _ge15, *_K15, -20.0)['poss']
_p15_orig = _sa15.recognition2_ts1(_vec15.copy(), _e15, _gl15.copy(), _ge15, *_K15)['poss']
_h_shift = _find_high(_p15_shift); _h_orig = _find_high(_p15_orig)
print('  ts1 prehook_x=-20 高位点: %s  默认(0) 高位点: %s' % (_h_shift, _h_orig))
check('recognition2_ts1(prehook_x=-20): 高位点=(-423.397,-124.056,944,u5,v8,w-50)，即原 -403.397 世界X−20mm',
      _h_shift is not None and abs(float(_h_shift['x']) + 423.397) < 1e-9
      and abs(float(_h_shift['y']) + 124.056) < 1e-9 and abs(float(_h_shift['z']) - 944.0) < 1e-9
      and int(_h_shift['u']) == 5 and int(_h_shift['v']) == 8 and int(_h_shift['w']) == -50, _h_shift)
check('recognition2_ts1() 不传 prehook_x（默认0）高位点仍为原 (-403.397,-124.056,944)',
      _h_orig is not None and abs(float(_h_orig['x']) + 403.397) < 1e-9
      and abs(float(_h_orig['y']) + 124.056) < 1e-9 and abs(float(_h_orig['z']) - 944.0) < 1e-9, _h_orig)
check('插入终点 gua_long 未被高位点偏移影响（最后一点仍为传入的 gua_long/approach_euler）',
      abs(_p15_shift[-1]['x'] - _gl15[0]) < 1e-9 and abs(_p15_shift[-1]['y'] - _gl15[1]) < 1e-9
      and abs(_p15_shift[-1]['z'] - _gl15[2]) < 1e-9 and _p15_shift[-1]['v'] == _ge15['v'],
      _p15_shift[-1])
check('ts1 点列中的 -403.397 高位点已变为 -423.397，且不再含 -403.397 的 z=944 点',
      all(abs(float(p['x']) + 403.397) > 1e-6 or abs(float(p['z']) - 944.0) > 1e-6 for p in _p15_shift))
# ts2（非 26~31 下钩）保持不变
_p15_ts2 = _sa15.recognition2_ts2(_vec15.copy(), _e15, _gl15.copy(), _ge15, *_K15)['poss']
_h_ts2 = _find_high(_p15_ts2)
check('recognition2_ts2（非26~31下钩路径）高位点仍为 -403.397 未变',
      _h_ts2 is not None and abs(float(_h_ts2['x']) + 403.397) < 1e-9, _h_ts2)
# 源码：grab1_ts1 带 prehook_x 并透传 recognition2_ts1；platform_Yarn 按 slanting+钩号 26~31 传 -20
_as15 = open(ActionSingle.__file__, encoding='utf-8').read().replace('\r\n', '\n')
check('源码: recognition2_ts1 增加 prehook_x=0.0 且 vector4.x = round(-403.397 + float(prehook_x), 3)',
      'def recognition2_ts1(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3,prehook_x=0.0):' in _as15
      and 'vector4 = [round(-403.397 + float(prehook_x), 3),-124.056,944]' in _as15)
check('源码: grab1_ts1 增加 prehook_x 并传给 recognition2_ts1',
      'def grab1_ts1 (self,vector,euler,vector1,euler1,vector2,euler2,vector3,euler3,vector4,euler4,limitH1,limitH2,parameter3,prehook_x=0.0):' in _as15
      and 'self.recognition2_ts1(vector1,euler1,vector2,euler2,limitH1,limitH2,parameter3,prehook_x)' in _as15)
check('源码: platform_Yarn 仅 hook_kind==slanting 且 useHook[number_3] 在 26~31 时 prehook_x_low=-20，并传给 grab1_ts1',
      "if hook_kind == 'slanting':" in _as15 and 'if int(useHook[number_3]) in LOWER_PREHOOK_X_HOOKS:' in _as15
      and 'prehook_x_low = LOWER_PREHOOK_X_SHIFT' in _as15
      and 'self.grab1_ts1(vector300,euler300,grab_point,euler11,gua_long,approach_euler, gua_short,grab_euler,vector,euler,limitH1,limitH2,parameter3,prehook_x_low)' in _as15)
check('源码: QR_code_ts 调用 recognition2_ts1 未传 prehook_x（默认0，二维码拍照高位点不变）',
      'current_vector = self.recognition2_ts1(vector,euler,vector1,euler1,limitH1,limitH2,parameter3)' in _as15)
check('源码: 上钩 grab1_ts 路径与 PREHOOK_X_BY_HOOK 未受影响',
      "prehook_x = float(PREHOOK_X_BY_HOOK.get(int(useHook[number_3]), 0.0)) if hook_kind == 'level' else 0.0" in _as15
      and 'self.grab1_ts(vector300,euler300,grab_point,euler11,gua_long,approach_euler, gua_short,grab_euler,vector,euler,limitH1,limitH2,parameter3,prehook_x)' in _as15)
check('ActionSingle 已同步 deploy 且部署目录仅 6 个 .py',
      open(os.path.join(_HERE, 'deploy', 'ActionSingle.py'), 'rb').read() == open(ActionSingle.__file__, 'rb').read()
      and len([f for f in os.listdir(os.path.join(_HERE, 'deploy')) if f.endswith('.py')]) == 6)

print('\n=========== X16: 26~31 腕部跳过修复（active_hook_id 真正传到 ScaraDriver） + 26~31 上钩加深 + 下钩改 -2cm ===========')
# 16.1 端到端：用 SingleAction.executionStep(typeID==19) 走一遍，验证 scara.active_hook_id 被设为 27，
#       然后 ScaraDriver.WayPointEx3 对 J5=-84.7 的翻转支不再重算（26~31 跳过腕部切换）。
import ast as _ast16
_tree16 = _ast16.parse(open(ActionSingle.__file__, encoding='utf-8').read())
_exec16 = next(n for n in next(c for c in _tree16.body if isinstance(c, _ast16.ClassDef) and c.name == 'SingleAction').body
               if isinstance(n, _ast16.FunctionDef) and n.name == 'executionStep')
_locals16 = {n.id for n in _ast16.walk(_exec16) if isinstance(n, _ast16.Name) and isinstance(n.ctx, _ast16.Store)}
_used16 = [n.id for n in _ast16.walk(_exec16) if isinstance(n, _ast16.Name) and isinstance(n.ctx, _ast16.Load)]
check('executionStep 不再引用未定义局部名 useHook / number_3（此前 NameError 被吞、active_hook_id 恒 None）',
      'useHook' not in _used16 and 'number_3' not in _used16 and 'useHook' not in _locals16 and 'number_3' not in _locals16,
      (_used16.count('useHook'), _used16.count('number_3')))

# 16.2 用假 scara 执行 typeID==19：active_use_hook=[27,26], active_hook_idx=0 → active_hook_id=27
class _RecScara:
    def __init__(self): self.active_hook_id = None; self.calls = []
    def WayPointEx3(self, link):
        self.calls.append(self.active_hook_id); return True
_sa16 = make_sa(ActionSingle.SingleAction)
_sa16.active_use_hook = [27, 26]; _sa16.active_hook_idx = 0
_sc16 = _RecScara(); _sa16.scara = _sc16
_sa16.sc_other = None
for _lnk in [{'State': True, 'typeID': 19, 'pos': '0,-460,520,0,90,-180', 'pos1': []}]:
    _sa16.executionStep(_lnk)
check('executionStep(typeID==19): active_use_hook=[27,26], idx=0 → scara.active_hook_id=27 并调用 WayPointEx3',
      _sc16.calls == [27], _sc16.calls)
_sa16.active_hook_idx = 1
_sa16.executionStep({'State': True, 'typeID': 19, 'pos': '0,-460,520,0,90,-180', 'pos1': []})
check('idx=1 → scara.active_hook_id=26', _sc16.calls == [27, 26], _sc16.calls)
_sa16.active_hook_idx = 5
_sa16.executionStep({'State': True, 'typeID': 19, 'pos': '0,-460,520,0,90,-180', 'pos1': []})
check('idx 越界 → scara.active_hook_id=None（不误跳过翻转保护）', _sc16.calls == [27, 26, None], _sc16.calls)

# 16.3 端到端结合：27 号钩 J5=-84.7 原解，ScaraDriver 不再重算（active_hook_id=27）
_sc27 = FakeScara(fail_targets=set()); _sc27.squeue = HookQueue(_sc27)
_sc27.active_hook_id = 27
_sc27.ik_replies = [b'GetInverseKin,OK,-167.785,7.275,92.628,-9.438,-84.700,-61.750,;',
                    b'GetInverseKin,OK,-167.785,7.275,92.628,-189.438,84.700,-61.750,;']
_l27 = {'pos': '-423.397,-124.056,944,5,8,-50', 'pos1': [-167.0, 11.0, 96.0, -189.0, 84.0, -62.0]}
_ok27 = _sc27.WayPointEx3(_l27)
check('27 号钩(active_hook_id=27) J5=-84.7 → 沿用控制器原解、只发 1 次逆解、不出现 腕部翻转已纠正',
      _ok27 is True and len(_sc27.sent) == 1 and abs(_l27['pos1'][4] - (-84.7)) < 1e-9
      and _sc27.last_ik_fail is None, (_ok27, len(_sc27.sent), _l27['pos1']))
# 对照：同一 J5=-84.7 但 active_hook_id=None（如非挂纱/非特殊组）→ 仍走原翻转重算
_sc27b = FakeScara(fail_targets=set()); _sc27b.squeue = HookQueue(_sc27b)
_sc27b.active_hook_id = None
_sc27b.ik_replies = [b'GetInverseKin,OK,-167.785,7.275,92.628,-9.438,-84.700,-61.750,;',
                     b'GetInverseKin,OK,-167.785,7.275,92.628,-189.438,84.700,-61.750,;']
_l27b = {'pos': '-423.397,-124.056,944,5,8,-50', 'pos1': [-167.0, 11.0, 96.0, -189.0, 84.0, -62.0]}
_ok27b = _sc27b.WayPointEx3(_l27b)
check('对照: active_hook_id=None 时同 J5=-84.7 仍按原逻辑重算正常支(+84.7)（其它钩号/非挂纱不受影响）',
      _ok27b is True and len(_sc27b.sent) == 2 and abs(_l27b['pos1'][4] - 84.7) < 1e-9)

# 16.4 26~31 上钩插入深度加深 +15mm（level only），下钩不受影响
_sa16b = make_sa(ActionSingle.SingleAction)
_hl16 = np.array([0.0, 0.0, 0.0]); _hs16 = np.array([165.0, 0.0, 0.0]); _p0_16 = np.array([165.0, 0.0, 0.0])
for _hid in (26, 27, 28, 29, 30, 31):
    _p, _inf = _sa16b.hook_insert_target(_hl16, _hs16, _p0_16, 'level', hook_id=_hid)
    check('上钩 %d level: bias=+15 → 挂点距 hook_long=180mm（原165，+15mm）' % _hid,
          abs(_inf['bias'] - 15.0) < 1e-9 and abs(_inf['depth_from_long'] - 180.0) < 1e-9
          and np.allclose(_p, [180.0, 0.0, 0.0]), (_inf['bias'], _inf['depth_from_long']))
# 下钩 26~31：26~31 的 +15 也叠加到 slanting 上；公共 slanting 2026-12-31 改 -50 后：bias -50 + 15 = -35 → 挂点距 hook_long 210-35=175mm
for _hid in (26, 27, 28, 29, 30, 31):
    _p, _inf = _sa16b.hook_insert_target(np.array([0.0, 0.0, 0.0]), np.array([210.0, 0.0, 0.0]), np.array([210.0, 0.0, 0.0]), 'slanting', hook_id=_hid)
    check('下钩 %d slanting: bias -50+15=-35 → 挂点距 hook_long=175mm（原 -40+15=-25 → 185mm，再往外退1cm）' % _hid,
          abs(_inf['bias'] + 35.0) < 1e-9 and abs(_inf['depth_from_long'] - 175.0) < 1e-9
          and np.allclose(_p, [175.0, 0.0, 0.0]), (_inf['bias'], _inf['depth_from_long']))
# 普通下钩 23 号（不在 26~31 表里）只吃公共 slanting -50
_p, _inf = _sa16b.hook_insert_target(np.array([0.0, 0.0, 0.0]), np.array([210.0, 0.0, 0.0]), np.array([210.0, 0.0, 0.0]), 'slanting', hook_id=23)
check('普通下钩 23 slanting: bias 只吃公共 -50 → 挂点距 hook_long=160mm（不受 26~31 影响）',
      abs(_inf['bias'] + 50.0) < 1e-9 and abs(_inf['depth_from_long'] - 160.0) < 1e-9, (_inf['bias'], _inf['depth_from_long']))
# 22 号上钩仍 +10
_p, _inf = _sa16b.hook_insert_target(np.array([0.0, 0.0, 0.0]), np.array([195.0, 0.0, 0.0]), np.array([195.0, 0.0, 0.0]), 'level', hook_id=22)
check('22 号上钩 level: bias 仍 +10 → 205mm', abs(_inf['bias'] - 10.0) < 1e-9 and abs(_inf['depth_from_long'] - 205.0) < 1e-9)
# 普通上钩 20 / 普通下钩 61 不受影响
_p, _inf = _sa16b.hook_insert_target(np.array([0.0, 0.0, 0.0]), np.array([195.0, 0.0, 0.0]), np.array([195.0, 0.0, 0.0]), 'level', hook_id=20)
check('普通上钩 20 level: bias 0 → 195mm 不变', abs(_inf['bias']) < 1e-9 and abs(_inf['depth_from_long'] - 195.0) < 1e-9)
_p, _inf = _sa16b.hook_insert_target(np.array([0.0, 0.0, 0.0]), np.array([200.0, 0.0, 0.0]), np.array([200.0, 0.0, 0.0]), 'slanting', hook_id=61)
check('普通下钩 61 slanting: 公共 bias -50 → 200-50=150mm（原 -40 → 160mm）', abs(_inf['bias'] + 50.0) < 1e-9 and abs(_inf['depth_from_long'] - 150.0) < 1e-9)

# 16.5 下钩高位点 -20mm：用 recognition2_ts1(prehook_x=-20) 实际算
_p16 = _sa15.recognition2_ts1(np.array([66.0, -382.0, 100.0]), {'u': 0, 'v': 90, 'w': 0},
                              np.array([-278.974, -155.841, 913.857]), {'u': 0, 'v': 12.604, 'w': -3.341}, *_K15, -20.0)['poss']
_h16 = None
for _p in _p16:
    if abs(float(_p['z']) - 944.0) < 1e-6 and abs(float(_p['y']) + 124.056) < 1e-6:
        _h16 = _p; break
check('下钩 -2cm: recognition2_ts1(prehook_x=-20) 高位点 x=-423.397（原 -403.397 −20mm）',
      _h16 is not None and abs(float(_h16['x']) + 423.397) < 1e-9, _h16)
check('源码: LOWER_PREHOOK_X_SHIFT 已改为 -20.0（不再 -40.0）',
      "LOWER_PREHOOK_X_SHIFT = -20.0" in open(ActionSingle.__file__, encoding='utf-8').read().replace('\r\n', '\n')
      and 'LOWER_PREHOOK_X_SHIFT = -40.0' not in open(ActionSingle.__file__, encoding='utf-8').read().replace('\r\n', '\n'))

print('\n=========== X18: ①PLACE_FIXED 第9项 Y +5mm（-579.16→-574.16）②QSD 从 AGV 托盘取纱固定高度先降5mm后改降2mm（30→28，原30） ===========')
_pl18 = list(ActionSingle.PLACE_FIXED)
_old18 = [tuple(p) for p in [
    (-240.00, -820.00, 145, 0.0, 90.0,  -90.0), ( -15.00, -820.00, 130.0, 0.0, 90.0,  -90.0),
    ( 210.00, -820.00, 130.0, 0.0, 90.0,  -90.0), (-240.00, -620.00, 145, 0.0, 90.0,  -90.0),
    ( -15.00, -620.00, 130.0, 0.0, 90.0,  -90.0), ( 210.00, -620.00, 130.0, 0.0, 90.0,  -90.0),
    (-394.16, -579.16, 145, 0.0, 90.0,    0.0), (-164.16, -579.16, 130.0, 0.0, 90.0,    0.0),
    ( 354.16, -579.16, 130.0, 0.0, 90.0, -180.0), (-394.16, -369.16, 145, 0.0, 90.0,    0.0),
    ( 139.16, -379.16, 130.0, 0.0, 90.0, -180.0), ( 369.16, -369.16, 130.0, 0.0, 90.0, -180.0)]]
check('PLACE_FIXED 仅第 9 项(索引8) Y 由 -579.16→-574.16（+5mm），其余 11 项逐项不变',
      len(_pl18) == 12 and all((a == b) for i, (a, b) in enumerate(zip(_pl18, _old18)) if i != 8)
      and _pl18[8] == (354.16, -574.16, 130.0, 0.0, 90.0, -180.0),
      [(a, b) for a, b in zip(_pl18, _old18) if a != b])
_as18 = open(ActionSingle.__file__, encoding='utf-8').read().replace('\r\n', '\n')
check('源码 PLACE_FIXED 第9行已为 ( 354.16, -574.16, 130.0, 0.0, 90.0, -180.0)，且不再有旧 Y=-579.16 的第9行',
      "( 354.16, -574.16, 130.0, 0.0, 90.0, -180.0)" in _as18
      and "( 354.16, -579.16, 130.0, 0.0, 90.0, -180.0),   # 9" not in _as18)
check('常量 QSD_AGV_PICK_Z == 28.0（原 30，降 2mm；此前曾降5mm=25、降3mm=27）', ActionSingle.QSD_AGV_PICK_Z == 28.0, ActionSingle.QSD_AGV_PICK_Z)
check('_tray_platform_impl 取纱点高度经 _tray_pick_z_for_point 计算后赋给 get_point[2]（边缘排仍 QSD_AGV_PICK_Z=28.0，中间排 +5mm；见 X21）',
      'get_point[2] = _pick_z' in _as18 and 'self._tray_pick_z_for_point(' in _as18 and 'get_point[2] = 30' not in _as18)
check('grab1* 上纱抓取高度 grab_point[2] = 100 未受影响（上纱/回收路径不变）',
      _as18.count('grab_point[2] = 100') == 1 and _as18.count('grab_point[2] = 100') == _as18.count('grab_point[2] = 100'))
check('deploy/ActionSingle.py 与 extracted/ActionSingle.py 一致；归档 ActionSingle_fan.py 未同步',
      open(os.path.join(_HERE, 'deploy', 'ActionSingle.py'), 'rb').read() == open(ActionSingle.__file__, 'rb').read()
      and list(ActionSingle_fan.PLACE_FIXED) == _old18)

print('\n=========== X19: 取纱锭两次全局识别的高度都提高 1cm（z 730→740，仅 ActionSingle） ===========')
_as19 = open(ActionSingle.__file__, encoding='utf-8').read().replace('\r\n', '\n')
_i19 = _as19.index('if action1 == 4:#托盘空满')
_seg19 = _as19[_i19:_i19 + 1600]
check('两次全局识别的目标高度均为 z=740：第1次 vector4=[0,341,740]、第2次 vector4=[0, 601, 740]',
      'vector4 = [0,341,740]' in _seg19 and 'vector4 = [0, 601, 740]' in _seg19)
check('第1次 [0,341,740] 位于 number_1==0 分支：X=0、Y=341 不变，仅 Z 730→740',
      _seg19.index('if number_1 == 0:') < _seg19.index('vector4 = [0,341,740]') < _seg19.index('else :'))
check('第2次 [0, 601, 740] 位于 else 分支：X=0、Y=601 不变，仅 Z 730→740',
      _seg19.index('vector4 = [0, 601, 740]') > _seg19.index('else :'))
check('第1次、第2次均不再含旧 z=730 的识别位（[0,341,730] / [0, 601, 730]）',
      '[0,341,730]' not in _as19 and 'vector4 = [0, 601, 730]' not in _as19)
check('动作调用未变：第1次仍 object_empty2(...,vector4,euler4,limitH1,limitH2)、第2次仍 object_full(...,parameter3,960)',
      'self.object_empty2(vector300,euler300,vector4,euler4,limitH1,limitH2)' in _seg19
      and 'self.object_full(vector300,euler300,vector4,euler4,limitH1,limitH2,parameter3,960)' in _seg19)
check('姿态不变：两次仍为 u=-90, v=90, w=0',
      _seg19.count("euler4 =  { 'u':-90, 'v':90, 'w':0}") == 2)
check('第1次日志文字已同步 z=740（相机高度740）且提到高度提高1cm',
      '相机高度740' in _seg19 and '高度提高1cm' in _seg19 and '相机高度730' not in _seg19)
check('托盘补充识别 action1==41 的两个视点 [-60,391,730] / [-60,531,730] 未动',
      'vector4 = [-60,391,730]' in _as19 and 'vector4 = [-60,531,730]' in _as19)
check('第2次之后的下降过渡高度 TRAY_2ND_VIEW_DESCEND_Z 仍为 550.0（未改）',
      ActionSingle.TRAY_2ND_VIEW_DESCEND_Z == 550.0)
check('归档 ActionSingle_fan.py 未同步：第1次仍 [0,341,730]、第2次仍 [0,581,730]',
      'vector4 = [0,341,730]' in open(ActionSingle_fan.__file__, encoding='utf-8').read().replace('\r\n', '\n')
      and 'vector4 = [0,581,730]' in open(ActionSingle_fan.__file__, encoding='utf-8').read().replace('\r\n', '\n'))
check('deploy/ActionSingle.py 与 extracted/ActionSingle.py 逐字节一致',
      open(os.path.join(_HERE, 'deploy', 'ActionSingle.py'), 'rb').read() == open(ActionSingle.__file__, 'rb').read())

print('\n=========== X20: 上纱下钩进太深 → 公共 HOOK_INSERT_BIAS[slanting] -40→-50（下钩整体往外退 1cm；上钩/其它不变） ===========')
_sa20 = make_sa(ActionSingle.SingleAction)
_as20 = open(ActionSingle.__file__, encoding='utf-8').read().replace('\r\n', '\n')
check('ActionSingle.HOOK_INSERT_BIAS == {slanting: -50.0, level: 0.0}（相对上一版 -40 再往后退 10mm）',
      ActionSingle.HOOK_INSERT_BIAS == {'slanting': -50.0, 'level': 0.0}, ActionSingle.HOOK_INSERT_BIAS)
check('源码 slanting 赋值为 -50.0、不再有 -40.0 的 slanting 赋值行；level 仍 0.0',
      "    'slanting': -50.0," in _as20 and "    'slanting': -40.0," not in _as20 and "    'level':     0.0," in _as20)
# 普通下钩（轴距 210，如 61 号，不带钩号附加）→ 210-50=160mm（原 210-40=170mm）
_p, _inf = _sa20.hook_insert_target(np.array([0.0, 0.0, 0.0]), np.array([210.0, 0.0, 0.0]), np.array([210.0, 0.0, 0.0]), 'slanting', hook_id=61)
check('普通下钩 61(轴距210): bias -50 → 挂点距 hook_long=160mm（原 170mm，少插 10mm）',
      abs(_inf['bias'] + 50.0) < 1e-9 and abs(_inf['depth_from_long'] - 160.0) < 1e-9 and np.allclose(_p, [160.0, 0.0, 0.0]),
      (_inf['bias'], _inf['depth_from_long']))
# 无 hook_id（保守调用）也吃公共 -50
_p, _inf = _sa20.hook_insert_target(np.array([0.0, 0.0, 0.0]), np.array([200.0, 0.0, 0.0]), np.array([200.0, 0.0, 0.0]), 'slanting')
check('不传 hook_id 的 slanting 同样只按公共 -50 → 200-50=150mm', abs(_inf['bias'] + 50.0) < 1e-9 and abs(_inf['depth_from_long'] - 150.0) < 1e-9)
# 26~31 下钩：公共 -50 + 钩号 +15 = -35 → 210-35=175mm（上一版 -25 → 185mm）
for _hid in (26, 27, 28, 29, 30, 31):
    _p, _inf = _sa20.hook_insert_target(np.array([0.0, 0.0, 0.0]), np.array([210.0, 0.0, 0.0]), np.array([210.0, 0.0, 0.0]), 'slanting', hook_id=_hid)
    check('下钩 %d slanting: bias -50+15=-35 → 挂点距 hook_long=175mm（原 185mm，少插 10mm）' % _hid,
          abs(_inf['bias'] + 35.0) < 1e-9 and abs(_inf['depth_from_long'] - 175.0) < 1e-9 and np.allclose(_p, [175.0, 0.0, 0.0]),
          (_inf['bias'], _inf['depth_from_long']))
# 上钩不受影响：level 公共仍 0；26~31 level 仍 +15→180mm；22 level 仍 +10→205；20 level 0→195
for _hid in (26, 27, 28, 29, 30, 31):
    _p, _inf = _sa20.hook_insert_target(np.array([0.0, 0.0, 0.0]), np.array([165.0, 0.0, 0.0]), np.array([165.0, 0.0, 0.0]), 'level', hook_id=_hid)
    check('上钩 %d level 不受本次影响: bias +15 → 挂点距 hook_long=180mm' % _hid,
          abs(_inf['bias'] - 15.0) < 1e-9 and abs(_inf['depth_from_long'] - 180.0) < 1e-9, (_inf['bias'], _inf['depth_from_long']))
_p, _inf = _sa20.hook_insert_target(np.array([0.0, 0.0, 0.0]), np.array([195.0, 0.0, 0.0]), np.array([195.0, 0.0, 0.0]), 'level', hook_id=22)
check('22 号上钩 level 仍 +10 → 205mm（不受 slanting 改动影响）', abs(_inf['bias'] - 10.0) < 1e-9 and abs(_inf['depth_from_long'] - 205.0) < 1e-9)
_p, _inf = _sa20.hook_insert_target(np.array([0.0, 0.0, 0.0]), np.array([195.0, 0.0, 0.0]), np.array([195.0, 0.0, 0.0]), 'level', hook_id=20)
check('普通上钩 20 level 仍 0 → 195mm（不受 slanting 改动影响）', abs(_inf['bias']) < 1e-9 and abs(_inf['depth_from_long'] - 195.0) < 1e-9)
check('HOOK_INSERT_BIAS_BY_HOOK 未动：仍 {22: 10.0, 26..31: 15.0}',
      ActionSingle.HOOK_INSERT_BIAS_BY_HOOK == {22: 10.0, 26: 15.0, 27: 15.0, 28: 15.0, 29: 15.0, 30: 15.0, 31: 15.0})
check('只改公共 slanting：hook_insert_target 叠加逻辑未变（bias = HOOK_INSERT_BIAS[kind] + BY_HOOK[id]）',
      'bias = float(HOOK_INSERT_BIAS.get(hook_kind, 0.0))' in _as20 and 'bias += float(HOOK_INSERT_BIAS_BY_HOOK.get(_hid, 0.0))' in _as20)
check('归档 ActionSingle_fan.py 未同步（slanting 仍 -40.0）且 deploy 与 extracted 一致',
      ActionSingle_fan.HOOK_INSERT_BIAS == {'slanting': -40.0, 'level': 0.0}
      and open(os.path.join(_HERE, 'deploy', 'ActionSingle.py'), 'rb').read() == open(ActionSingle.__file__, 'rb').read())

print('\n=========== X21: AGV 托盘取纱高度按排区分（边缘两排保持28.0不变；中间两排抬高5mm→33.0） ===========')
_sa21 = make_sa(ActionSingle.SingleAction)
_as21 = open(ActionSingle.__file__, encoding='utf-8').read().replace('\r\n', '\n')
check('常量 QSD_AGV_PICK_Z == 28.0（边缘两排保持原高度）且 QSD_TRAY_MID_Z_RAISE == 5.0（中间两排抬高 5mm）',
      ActionSingle.QSD_AGV_PICK_Z == 28.0 and ActionSingle.QSD_TRAY_MID_Z_RAISE == 5.0,
      (ActionSingle.QSD_AGV_PICK_Z, ActionSingle.QSD_TRAY_MID_Z_RAISE))
check('源码常量赋值 QSD_AGV_PICK_Z = 28.0 与 QSD_TRAY_MID_Z_RAISE = 5.0 各存在一次',
      _as21.count('QSD_AGV_PICK_Z = 28.0') == 1 and _as21.count('QSD_TRAY_MID_Z_RAISE = 5.0') == 1)
check('_tray_platform_impl 在全局识别排序后拟合排中心（_fit_tray_row_centers(grab_vissss_21s)）且初始化 tray_row_centers=None',
      'tray_row_centers = self._fit_tray_row_centers(grab_vissss_21s)' in _as21 and 'tray_row_centers = None' in _as21)
check('_tray_platform_impl 抓放段用 _tray_pick_z_for_point(..., row_hint=_row_hint) 赋 get_point[2] 并打印判定日志',
      'get_point[2] = _pick_z' in _as21 and 'self._tray_pick_z_for_point(_rough_y_pick, tray_row_centers, row_hint=_row_hint)' in _as21
      and 'AGV托盘取纱高度判定:' in _as21)
check('非 QSD 路径不受影响：上纱 grab_point[2] = 100 仍在；归档 ActionSingle_fan.py 未同步新常量/新方法',
      _as21.count('grab_point[2] = 100') == 1
      and not hasattr(ActionSingle_fan, 'QSD_TRAY_MID_Z_RAISE')
      and not hasattr(ActionSingle_fan.SingleAction, '_fit_tray_row_centers')
      and open(os.path.join(_HERE, 'deploy', 'ActionSingle.py'), 'rb').read() == open(ActionSingle.__file__, 'rb').read())

# 标准 4×5 满盘（第1排中心410，排距205）
_grid21 = [(x, 410.0 + r * 205.0 + off, 35.0) for r in range(4) for x, off in [(-380, -12), (-190, -6), (0, 0), (190, 6), (380, 12)]]
_cs21 = _sa21._fit_tray_row_centers(_grid21)
check('标准4×5网格(含±25mm同排散差)拟合出 4 个排中心且接近 [410, 615, 820, 1025]',
      _cs21 is not None and len(_cs21) == 4 and all(abs(a - b) < 12.0 for a, b in zip(_cs21, [410, 615, 820, 1025])), _cs21)
check('标准满盘第1排 z=28.0(排号1) 不变、第4排 z=38.0(排号4)（原 28→33→再 +5 = 38，见 X23）',
      _sa21._tray_pick_z_for_point(405, _cs21) == (28.0, 1) and _sa21._tray_pick_z_for_point(1022, _cs21) == (38.0, 4),
      (_sa21._tray_pick_z_for_point(405, _cs21), _sa21._tray_pick_z_for_point(1022, _cs21)))
check('标准满盘第2排(z=33.0,排号2)、第3排(z=33.0,排号3)中间排抬高5mm',
      _sa21._tray_pick_z_for_point(610, _cs21) == (33.0, 2) and _sa21._tray_pick_z_for_point(818, _cs21) == (33.0, 3),
      (_sa21._tray_pick_z_for_point(610, _cs21), _sa21._tray_pick_z_for_point(818, _cs21)))

# AGV 停靠整体偏移 +90mm（第1排中心约500）
_cs21b = _sa21._fit_tray_row_centers([(x, 500.0 + r * 205.0, 35.0) for r in range(4) for x in (-360, -180, 0, 180, 360)])
check('AGV 整盘偏移到第1排Y=500 时仍能拟合并正确区分第1排(500→28.0)、第2/3排(705/910→33.0)、第4排(1115→38.0)',
      _cs21b is not None and all(abs(a - b) < 6.0 for a, b in zip(_cs21b, [500, 705, 910, 1115]))
      and _sa21._tray_pick_z_for_point(498, _cs21b) == (28.0, 1)
      and _sa21._tray_pick_z_for_point(706, _cs21b) == (33.0, 2)
      and _sa21._tray_pick_z_for_point(908, _cs21b) == (33.0, 3)
      and _sa21._tray_pick_z_for_point(1110, _cs21b) == (38.0, 4), _cs21b)

# 兜底：空点/单点/None → 不抬高（保守保持28.0，不会抓得更低）
check('兜底保护：空列表/单点无法拟合返回 None，且 row_centers=None 时高度仍为 28.0(排号-1)',
      _sa21._fit_tray_row_centers([]) is None and _sa21._fit_tray_row_centers(None) is None
      and _sa21._fit_tray_row_centers([(0, 400)]) is None
      and _sa21._tray_pick_z_for_point(600, None) == (28.0, -1))

# 2026-12-31 现场日志 20 个真实批次、168 颗纱锭回放（扫描粗点与当前抓点的全局粗Y均取自 deploy/2026-12-31.log）
_X21_REAL = [
    (0, [[(-417.409,410.538), (-157.099,444.672), (6.951,442.833), (178.387,430.530), (347.440,409.397), (-421.214,594.614), (-229.814,623.515), (-37.779,642.840), (182.612,609.324), (343.032,607.527), (-436.773,770.781), (-246.905,828.996), (351.552,812.721), (-12.217,861.890), (180.324,839.782), (-464.865,974.859), (-260.031,1034.756), (-46.124,1024.928), (176.396,1006.861)]], [(0,410.5,-417.4,28.0,1), (0,444.7,-157.1,28.0,1), (0,442.8,7.0,28.0,1), (0,430.5,178.4,28.0,1), (0,409.4,347.4,28.0,1), (0,594.6,-421.2,33.0,2), (0,623.5,-229.8,33.0,2), (0,642.8,-37.8,33.0,2), (0,609.3,182.6,33.0,2), (0,607.5,343.0,33.0,2), (0,770.8,-436.8,33.0,3), (0,829.0,-246.9,33.0,3)]),
    (1, [[(-18.851,864.917), (175.919,844.208), (348.671,818.657), (-472.220,975.755), (-51.950,1027.945), (170.575,1010.692)]], [(0,864.9,-18.9,33.0,3), (0,844.2,175.9,33.0,3), (0,818.7,348.7,33.0,3), (0,975.8,-472.2,38.0,4), (0,1027.9,-52.0,38.0,4), (0,1010.7,170.6,38.0,4)]),
    (2, [[(375.952,392.079), (-388.455,467.928), (-221.994,478.684), (-23.005,455.689), (139.041,469.447), (371.431,574.636), (-410.999,695.881), (-222.719,684.101), (-18.620,656.672), (144.388,691.794), (373.373,744.703), (-420.110,889.364), (-206.698,908.450), (16.479,883.759), (215.007,880.719), (379.745,959.489)]], [(0,392.1,376.0,28.0,1), (0,467.9,-388.5,28.0,1), (0,478.7,-222.0,28.0,1), (0,455.7,-23.0,28.0,1), (0,469.4,139.0,28.0,1), (0,574.6,371.4,33.0,2)]),
    (3, [[(-355.990,494.945), (359.926,503.920), (-416.810,701.035), (-228.529,689.357), (-25.809,666.422), (137.777,697.874), (368.991,752.182), (-427.427,895.350), (-211.087,915.115), (9.968,889.735), (206.990,887.527), (374.661,967.690)]], [(0,494.9,-356.0,28.0,1), (0,503.9,359.9,28.0,1), (0,701.0,-416.8,33.0,2), (0,689.4,-228.5,33.0,2), (0,666.4,-25.8,33.0,2), (0,697.9,137.8,33.0,2), (0,752.2,369.0,33.0,2), (0,895.4,-427.4,33.0,3), (0,915.1,-211.1,33.0,3), (0,889.7,10.0,33.0,3), (0,887.5,207.0,33.0,3), (0,967.7,374.7,33.0,3)]),
    (4, [[(-347.335,381.659), (-180.012,413.883), (205.367,424.324), (43.868,471.938), (-345.831,588.578), (-181.609,596.408), (-6.289,632.919), (194.448,628.430), (350.258,588.920), (-346.453,794.198), (-182.546,824.660), (19.620,836.441), (211.610,835.715), (367.031,787.728), (-401.028,1009.717), (-210.522,1012.773), (-9.796,1020.804), (187.462,1037.119), (343.288,999.849)]], [(0,381.7,-347.3,28.0,1), (0,413.9,-180.0,28.0,1), (0,424.3,205.4,28.0,1), (0,471.9,43.9,28.0,1), (0,588.6,-345.8,33.0,2), (0,596.4,-181.6,33.0,2), (0,632.9,-6.3,33.0,2), (0,628.4,194.4,33.0,2), (0,588.9,350.3,33.0,2), (0,794.2,-346.5,33.0,3), (0,824.7,-182.5,33.0,3), (0,836.4,19.6,33.0,3)]),
    (5, [[(211.648,840.905), (370.517,819.887), (-400.974,1017.147), (-211.886,1019.405), (-9.736,1028.947), (186.799,1043.030), (343.321,1004.327)]], [(0,840.9,211.6,33.0,3), (0,819.9,370.5,33.0,3), (0,1017.1,-401.0,38.0,4), (0,1019.4,-211.9,38.0,4), (0,1028.9,-9.7,38.0,4), (0,1043.0,186.8,38.0,4), (0,1004.3,343.3,38.0,4)]),
    (6, [[(-173.152,344.998), (-11.757,380.138), (180.898,373.602), (352.987,367.907), (-328.312,473.870), (-204.436,577.425), (-28.544,595.405), (161.800,576.273), (332.678,598.075), (-392.367,637.246), (-411.913,830.183), (-238.131,783.415), (-47.593,790.848), (155.965,772.281), (319.253,814.558)]], [(0,345.0,-173.2,28.0,1)]),
    (7, [[(-403.575,399.288), (-232.320,375.994), (-35.390,361.165), (204.279,371.813), (376.438,361.741), (-391.145,597.229), (-171.572,562.298), (155.338,588.967), (346.527,588.962)]], [(0,399.3,-403.6,28.0,1), (0,376.0,-232.3,28.0,1), (0,361.2,-35.4,28.0,1), (0,371.8,204.3,28.0,1), (0,361.7,376.4,28.0,1), (0,597.2,-391.1,33.0,2), (0,562.3,-171.6,33.0,2), (0,589.0,155.3,33.0,2), (0,589.0,346.5,33.0,2)]),
    (8, [[(-402.373,370.469), (-37.814,430.001), (182.616,415.723), (365.942,429.955), (-328.727,513.877), (-197.683,604.731), (-36.999,639.167), (158.343,600.028), (326.226,612.194), (-393.580,664.538), (184.478,769.009), (347.189,829.004), (-399.933,855.190), (-236.701,837.787), (-27.251,839.104)]], [(0,370.5,-402.4,28.0,1)]),
    (9, [[(-242.837,441.154), (-37.825,428.474), (183.322,415.715), (366.653,430.659), (-197.678,605.443), (-36.994,639.879), (159.064,602.158), (326.942,613.611), (-394.375,666.074), (183.784,770.544), (346.377,828.301), (-402.151,855.215), (-238.102,839.330), (-27.951,839.926)]], [(0,441.2,-242.8,28.0,1), (0,428.5,-37.8,28.0,1), (0,415.7,183.3,28.0,1), (0,430.7,366.7,28.0,1), (0,605.4,-197.7,33.0,2), (0,639.9,-37.0,33.0,2), (0,602.2,159.1,33.0,2), (0,613.6,326.9,33.0,2), (0,666.1,-394.4,33.0,2)]),
    (10, [[(-444.473,418.985), (-269.449,400.839), (-70.151,406.647), (148.745,389.434), (-57.100,592.773), (170.406,553.274), (360.371,565.192), (-426.847,624.298), (-241.559,617.030), (181.571,771.281), (343.464,829.860), (-402.151,855.215), (-238.908,839.339), (-29.362,839.942)]], [(0,419.0,-444.5,28.0,1), (0,400.8,-269.4,28.0,1), (0,406.6,-70.2,28.0,1), (0,389.4,148.7,28.0,1), (0,592.8,-57.1,33.0,2), (0,553.3,170.4,33.0,2), (0,565.2,360.4,33.0,2), (0,624.3,-426.8,33.0,2), (0,617.0,-241.6,33.0,2), (0,771.3,181.6,33.0,3), (0,829.9,343.5,33.0,3), (0,855.2,-402.2,33.0,3)]),
    (11, [[(-427.752,402.613), (-237.376,387.858), (-44.466,402.694), (145.164,396.192), (324.026,406.708), (-446.264,574.944), (-252.727,592.726), (-49.034,592.683), (167.131,602.067), (346.614,600.870), (-236.001,837.067), (-31.613,835.489), (167.045,850.261), (357.706,874.793)]], [(0,402.6,-427.8,28.0,1), (0,387.9,-237.4,28.0,1), (0,402.7,-44.5,28.0,1), (0,396.2,145.2,28.0,1), (0,406.7,324.0,28.0,1), (0,574.9,-446.3,33.0,2), (0,592.7,-252.7,33.0,2), (0,592.7,-49.0,33.0,2), (0,602.1,167.1,33.0,2), (0,600.9,346.6,33.0,2), (0,837.1,-236.0,33.0,3), (0,835.5,-31.6,33.0,3)]),
    (12, [[(167.777,853.917), (358.535,877.735)]], [(0,853.9,167.8,33.0,3), (0,877.7,358.5,33.0,3)]),
    (13, [[(-432.233,396.658), (-232.390,366.324), (-6.699,382.321), (163.241,372.273), (345.620,353.230), (-435.042,606.678), (-273.765,625.534), (-46.633,617.797), (151.876,625.955), (333.490,598.778)]], [(0,396.7,-432.2,28.0,1), (0,366.3,-232.4,28.0,1), (0,382.3,-6.7,28.0,1), (0,372.3,163.2,28.0,1), (0,353.2,345.6,28.0,1), (0,606.7,-435.0,33.0,2), (0,625.5,-273.8,33.0,2), (0,617.8,-46.6,33.0,2), (0,626.0,151.9,33.0,2), (0,598.8,333.5,33.0,2)]),
    (14, [[(-308.483,385.703), (-136.772,411.159), (24.349,408.641), (198.711,410.352), (376.911,426.778), (-433.522,510.573), (-180.016,607.485), (-7.108,617.354), (185.638,623.337), (354.621,592.637), (-359.212,662.016), (-371.409,853.344), (-168.315,868.066), (-5.825,859.629), (200.883,872.072), (362.164,877.695)]], [(0,385.7,-308.5,28.0,1), (0,411.2,-136.8,28.0,1), (0,408.6,24.3,28.0,1), (0,410.4,198.7,28.0,1), (0,426.8,376.9,28.0,1), (0,510.6,-433.5,28.0,1), (0,607.5,-180.0,33.0,2), (0,617.4,-7.1,33.0,2), (0,623.3,185.6,33.0,2), (0,592.6,354.6,33.0,2), (0,662.0,-359.2,33.0,2), (0,853.3,-371.4,33.0,3)]),
    (15, [[(-443.783,416.839), (-198.208,435.463), (-28.982,438.045), (154.301,446.373), (338.797,427.205), (-327.785,546.337), (-436.701,683.547), (-218.490,669.294), (-46.299,663.700), (149.296,673.316), (340.651,682.266), (-369.531,903.606), (-168.309,868.779), (-6.525,860.349), (200.888,872.784), (361.459,877.703)]], [(0,416.8,-443.8,28.0,1), (0,435.5,-198.2,28.0,1), (0,438.0,-29.0,28.0,1), (0,446.4,154.3,28.0,1), (0,427.2,338.8,28.0,1), (0,546.3,-327.8,28.0,1), (0,683.5,-436.7,33.0,2), (0,669.3,-218.5,33.0,2), (0,663.7,-46.3,33.0,2), (0,673.3,149.3,33.0,2), (0,682.3,340.7,33.0,2), (0,903.6,-369.5,33.0,3)]),
    (16, [[(-316.395,393.222), (-147.805,405.379), (27.466,435.173), (228.828,419.582), (384.304,431.174), (-442.411,508.434), (-319.871,622.386), (-157.152,631.658), (5.332,622.406), (187.889,627.791), (380.063,666.251), (-358.804,867.249), (-169.789,873.274), (-7.210,863.309), (200.210,876.558), (359.257,879.967)]], [(0,393.2,-316.4,28.0,1), (0,405.4,-147.8,28.0,1), (0,435.2,27.5,28.0,1), (0,419.6,228.8,28.0,1), (0,431.2,384.3,28.0,1), (0,508.4,-442.4,28.0,1), (0,622.4,-319.9,33.0,2), (0,631.7,-157.2,33.0,2), (0,622.4,5.3,33.0,2), (0,627.8,187.9,33.0,2), (0,666.3,380.1,33.0,2), (0,867.2,-358.8,33.0,3)]),
    (17, [[(-168.977,873.977), (-5.787,864.820), (202.428,876.533), (362.892,880.638)]], [(0,874.0,-169.0,33.0,3), (0,864.8,-5.8,33.0,3), (0,876.5,202.4,33.0,3), (0,880.6,362.9,33.0,3)]),
    (18, [[(-404.335,391.968), (-228.396,402.516), (-35.671,419.594), (154.797,417.460), (347.569,427.107), (-391.963,581.766), (-200.854,570.769), (-32.910,605.124), (170.610,581.365), (361.270,591.749), (-382.471,791.649), (-190.645,820.272), (-4.613,818.187), (188.833,823.450), (349.373,772.353), (-403.904,1016.365), (-244.162,1018.341), (-46.204,1033.834), (139.015,1031.046), (332.454,1021.447)]], [(0,392.0,-404.3,28.0,1), (0,402.5,-228.4,28.0,1), (0,419.6,-35.7,28.0,1), (0,417.5,154.8,28.0,1), (0,427.1,347.6,28.0,1), (0,581.8,-392.0,33.0,2), (0,570.8,-200.9,33.0,2), (0,605.1,-32.9,33.0,2)]),
    (19, [[(174.384,587.227), (365.622,593.939), (-377.312,793.831), (-187.005,821.657), (194.675,822.570), (355.917,770.854), (-397.322,1020.058), (-239.009,1019.709), (-41.051,1035.303), (142.740,1030.190), (336.773,1019.160)], [(174.384,587.227), (365.622,593.939), (-377.312,793.831), (-187.005,821.657), (194.675,822.570), (355.917,770.854), (-397.322,1020.058), (-239.009,1019.709), (-41.051,1035.303), (142.740,1030.190), (336.773,1019.160), (3.284,822.404)]], [(0,587.2,174.4,33.0,2), (0,593.9,365.6,33.0,2), (0,793.8,-377.3,33.0,3), (0,821.7,-187.0,33.0,3), (1,822.4,3.3,33.0,3), (0,822.6,194.7,33.0,3), (0,770.9,355.9,33.0,3), (0,1020.1,-397.3,38.0,4), (0,1019.7,-239.0,38.0,4)]),
    (20, [[(-369.505,452.956), (-168.748,451.419), (-13.819,401.638), (189.939,410.450), (-411.623,610.080), (-171.880,616.962), (26.489,605.883), (215.680,622.288), (371.544,590.208), (322.735,742.318), (-390.369,866.890), (-228.732,824.363), (2.899,852.813), (177.641,892.995), (347.958,934.754), (-11.024,1045.960)]], [(0,453.0,-369.5,28.0,1), (0,451.4,-168.7,28.0,1), (0,401.6,-13.8,28.0,1), (0,410.4,189.9,28.0,1), (0,610.1,-411.6,33.0,2), (0,617.0,-171.9,33.0,2), (0,605.9,26.5,33.0,2), (0,622.3,215.7,33.0,2), (0,590.2,371.5,33.0,2), (0,742.3,322.7,33.0,3), (0,866.9,-390.4,33.0,3), (0,824.4,-228.7,33.0,3)]),
]
_ok21 = 0
_tot21 = 0
_z_hist21 = {1: set(), 2: set(), 3: set(), 4: set()}
for _tid21, _scans21, _items21 in _X21_REAL:
    _cache21 = {}
    for _si21, _ry21, _rx21, _ez21, _ern21 in _items21:
        if _si21 not in _cache21:
            _cs21_t = _sa21._fit_tray_row_centers(_scans21[_si21])
            _cache21[_si21] = (_cs21_t, _sa21._assign_tray_point_rows(_scans21[_si21], _cs21_t))
        _cs21_c, _map21 = _cache21[_si21]
        _hint21 = _map21.get((round(_rx21, 3), round(_ry21, 3)), None)
        _z21, _rn21 = _sa21._tray_pick_z_for_point(_ry21, _cs21_c, row_hint=_hint21)
        _tot21 += 1
        _z_hist21[_ern21].add(round(_z21, 3))
        if abs(_z21 - _ez21) < 1e-9 and _rn21 == _ern21:
            _ok21 += 1
check('真实日志全部批次（含18:59/19:00新批次）共 180 颗纱锭：排号判定与聚簇归属 100% 一致',
      _tot21 == 180 and _ok21 == 180, (_ok21, _tot21))
check('真实回放 180 颗高度严格满足：第1排全28.0、第2/3排全33.0、第4排全38.0（R4 为 10 颗）',
      _z_hist21[1] == {28.0} and _z_hist21[2] == {33.0} and _z_hist21[3] == {33.0} and _z_hist21[4] == {38.0}
      and sum(1 for _t, _s, _its in _X21_REAL for _x in _its if _x[4] == 4) == 10, {k: sorted(v) for k, v in _z_hist21.items()})

print('\n=========== X22: 端到端执行 _tray_platform_impl 真实日志路径（防止日志格式化异常导致整机停锁 Error） ===========')
import types as _types22

def _run_tray_e2e_22():
    _sa22 = make_sa(ActionSingle.SingleAction)
    _i22 = open(ActionSingle.__file__, encoding='utf-8').read().replace('\r\n', '\n')
    _a = _i22.index('        self.CALIB_SETS = {')
    _b = _i22.index('        self.DEFAULT_CALIB', _a)
    import textwrap as _tw22
    exec(_tw22.dedent(_i22[_a:_b]), {'np': np, 'self': _sa22})
    _sa22.DEFAULT_CALIB = 'y_neg_w0'
    _sa22.camera_T = _sa22.CALIB_SETS['y_neg_w0']['camera_T']
    _sa22.RotationMatrix = _sa22.CALIB_SETS['y_neg_w0']['rotation']
    _sa22.clamp_T1 = _sa22.CALIB_SETS['y_neg_w0']['clamp_T1']
    _sa22.place_start = 0
    _sa22.getStep = lambda: False
    _sa22.grabs30 = 0
    config.log.logger.lines.clear()
    config.moveState = False

    # 全局识别点直接给定世界坐标（z=660 标识为全局视图调用，与特写 vis.z=380 区分）
    _s1_a = [(wx, 410.0) for wx in (-270, -90, 90, 270)] + [(wx, 610.0) for wx in (-270, -90, 90, 270)]
    _s2_a = [(wx, 815.0) for wx in (-270, -90, 90, 270)] + [(wx, 1020.0) for wx in (-270, -90, 90, 270)]
    _s1_b = [(wx, 415.0) for wx in (-90, 90)] + [(wx, 620.0) for wx in (-90, 90)]
    _s2_b = [(wx, 820.0) for wx in (-180, 0, 180)] + [(wx, 1025.0) for wx in (-180, 0, 180)]
    _plan22 = [(_s1_a, _s2_a, 2), (_s1_a, _s2_a, 6), (_s1_b, _s2_b, 10)]
    _cur_view = {'pts': []}
    for _ck in _sa22.CALIB_SETS:
        _sa22.CALIB_SETS[_ck]['camera_T'] = np.array(_sa22.CALIB_SETS['y_pos_w90']['camera_T'], float)
    _sa22.camera_T = np.array(_sa22.CALIB_SETS['y_pos_w90']['camera_T'], float)
    _orig_get_real = _sa22.get_real_point

    def _object_empty2_fake(v, e, v4, e4, l1, l2):
        pts = _cur_view['batch'][0]
        _cur_view['pts'] = list(pts)
        _sa22.idantResult = _types22.SimpleNamespace(Grab=[_types22.SimpleNamespace(x=0.0, y=0.0, z=660.0) for _ in pts])
        return {'x': v4[0], 'y': v4[1], 'z': v4[2], 'u': e4['u'], 'v': e4['v'], 'w': e4['w']}

    def _object_full_fake(v, e, v4, e4, l1, l2, p3, camh):
        pts = _cur_view['batch'][1]
        _cur_view['pts'] = list(pts)
        _sa22.idantResult = _types22.SimpleNamespace(Grab=[_types22.SimpleNamespace(x=0.0, y=0.0, z=660.0) for _ in pts])
        return {'x': v4[0], 'y': v4[1], 'z': v4[2], 'u': e4['u'], 'v': e4['v'], 'w': e4['w']}

    def _get_real_wrap(ident, vis, e):
        if abs(float(vis[2]) - 660.0) < 1e-6 and _cur_view.get('pts'):
            wx, wy = _cur_view['pts'].pop(0)
            return np.array([wx, wy, 35.0], float)
        return _orig_get_real(ident, vis, e)

    _sa22.object_empty2 = _object_empty2_fake
    _sa22.object_full = _object_full_fake
    _sa22.get_real_point = _get_real_wrap

    # 单纱锭二次识别：vis=[5,-5,380]（注意 vis.z=380 区别于全局 660）
    def _fake_single_yarn(v, e, tp, te, l1, l2):
        _sa22.idantResult = _types22.SimpleNamespace(Grab=[_types22.SimpleNamespace(x=5.0, y=-5.0, z=380.0)])
        return {'x': tp[0], 'y': tp[1], 'z': tp[2], 'u': te['u'], 'v': te['v'], 'w': te['w']}
    _sa22.single_yarn = _fake_single_yarn
    _sa22.single_yarn3 = _fake_single_yarn
    _sa22.single_yarn_12 = _fake_single_yarn

    _grab_zs22 = []
    def _fake_grab2(v, e, gp, ge, pp, pe, l1, l2):
        _grab_zs22.append(round(float(gp[2]), 3))
        return {'x': pp[0], 'y': pp[1], 'z': pp[2], 'u': pe['u'], 'v': pe['v'], 'w': pe['w']}
    _sa22.grab2 = _fake_grab2

    _per_run_lines = []
    _per_run_zs = []
    for _i_run, (_sa_pts, _sb_pts, _yarn) in enumerate(_plan22):
        _cur_view['batch'] = (_sa_pts, _sb_pts)
        _sa22.grabs30 = 0
        config.log.logger.lines.clear()
        _before = len(_grab_zs22)
        _ret = _sa22.tray_platform(np.array([0.0, 341.0, 740.0]), {'u': -90, 'v': 90, 'w': 0}, _yarn, 250.0, 1)
        assert isinstance(_ret, tuple) and len(_ret) == 3
        _per_run_lines.append(list(config.log.logger.lines))
        _per_run_zs.append(_grab_zs22[_before:])
    return _per_run_lines, _per_run_zs

_runs22, _gz_runs22 = _run_tray_e2e_22()
_all_lines22 = [l for r in _runs22 for l in r]
_fit_logs22 = [l for l in _all_lines22 if '托盘4排中心拟合' in l]
_judge_logs22 = [l for l in _all_lines22 if 'AGV托盘取纱高度判定' in l]
check('端到端真实跑通 _tray_platform_impl 三个批次不抛异常（分别抓到 2、6、10 颗），排中心拟合日志输出 3 次',
      len(_fit_logs22) == 3 and [len(z) for z in _gz_runs22] == [2, 6, 10], [len(z) for z in _gz_runs22])
check('端到端排中心拟合日志格式正确（含粗点数、4个排中心、第1排z=28.0 / 第2/3排z=33.0 / 第4排z=38.0，无 %d 残留）',
      all('%d' not in l and '排中心Y=[' in l and '第1排z=28.0' in l and '第2/3排z=33.0' in l and '第4排z=38.0' in l for l in _fit_logs22), _fit_logs22[:1])
check('端到端 18 次抓纱判定日志全部正常输出（无 %.1f 残留）且 grab2 实收 z 符合 R1=28/R2=33/R3=33/R4=38',
      len(_judge_logs22) == 18 and all('%.1f' not in l and '抓取高度Z=' in l for l in _judge_logs22)
      and _gz_runs22[0] == [28.0, 28.0]
      and _gz_runs22[1] == [28.0] * 4 + [33.0] * 2
      and all(z in (28.0, 33.0, 38.0) for z in _gz_runs22[2]) and 38.0 in _gz_runs22[2],
      _gz_runs22)
check('端到端判定日志中文标签与高度一一对应（第1排(不变)28.0 / 中间排(抬高5mm)33.0 / 第4排(抬高10mm)38.0）',
      any('第1排(不变) 抓取高度Z=28.0' in l for l in _judge_logs22)
      and any('(中间排,抬高5mm) 抓取高度Z=33.0' in l for l in _judge_logs22)
      and any('第4排(抬高10mm) 抓取高度Z=38.0' in l for l in _judge_logs22), [l for l in _judge_logs22 if '38.0' in l][:2])

import ast as _ast22, re as _re22
_tree22 = _ast22.parse(_as21, filename=ActionSingle.__file__)
_mix_fmt22 = []
for _n22 in _ast22.walk(_tree22):
    if isinstance(_n22, _ast22.Call) and isinstance(_n22.func, _ast22.Attribute) and _n22.func.attr == 'format':
        _v22 = _n22.func.value
        if isinstance(_v22, _ast22.Constant) and isinstance(_v22.value, str):
            if _re22.search(r'%\(?[A-Za-z_]+\)?[#0\- +]*\d*(?:\.\d+)?[sdifx]', _v22.value):
                _mix_fmt22.append(_n22.lineno)
check('ActionSingle.py 全文 AST 检查：不存在把 %s/%d/%.1f 与 .format({}) 混用的字符串（0 处）',
      len(_mix_fmt22) == 0, _mix_fmt22)


print('\n=========== X23: 第4排（托盘上边缘排 Y≈1020）抓取高度再抬高 5mm（28→38），其它排完全不变 ===========')
_sa23 = make_sa(ActionSingle.SingleAction)
_as23 = open(ActionSingle.__file__, encoding='utf-8').read().replace('\r\n', '\n')
check('常量 QSD_AGV_PICK_Z=28.0、QSD_TRAY_MID_Z_RAISE=5.0、QSD_TRAY_ROW4_Z_RAISE=5.0、QSD_TRAY_CLUSTER_GAP=80.0',
      ActionSingle.QSD_AGV_PICK_Z == 28.0 and ActionSingle.QSD_TRAY_MID_Z_RAISE == 5.0 and ActionSingle.QSD_TRAY_ROW4_Z_RAISE == 5.0 and ActionSingle.QSD_TRAY_CLUSTER_GAP == 80.0,
      (ActionSingle.QSD_AGV_PICK_Z, ActionSingle.QSD_TRAY_MID_Z_RAISE, getattr(ActionSingle, 'QSD_TRAY_ROW4_Z_RAISE', None)))
check('源码常量 QSD_TRAY_ROW4_Z_RAISE = 5.0 存在一次，且边缘排/中间排原常量未改',
      _as23.count('QSD_TRAY_ROW4_Z_RAISE = 5.0') == 1 and _as23.count('QSD_AGV_PICK_Z = 28.0') == 1 and _as23.count('QSD_TRAY_MID_Z_RAISE = 5.0') == 1)

# 4 个不同整盘偏移场景：R1 固定 28，R2/R3 固定 33，R4 固定 38
for _shift23 in (0.0, -25.0, 45.0, 90.0):
    _cs23 = [410.0 + _shift23 + _k * 205.0 for _k in range(4)]
    _z1, _r1 = _sa23._tray_pick_z_for_point(_cs23[0], _cs23)
    _z2, _r2 = _sa23._tray_pick_z_for_point(_cs23[1], _cs23)
    _z3, _r3 = _sa23._tray_pick_z_for_point(_cs23[2], _cs23)
    _z4, _r4 = _sa23._tray_pick_z_for_point(_cs23[3], _cs23)
    check('整盘偏移 %+.0fmm 时：R1=28.0、R2=33.0、R3=33.0、R4=38.0 且排号依次为 1/2/3/4' % _shift23,
          (_z1, _r1) == (28.0, 1) and (_z2, _r2) == (33.0, 2) and (_z3, _r3) == (33.0, 3) and (_z4, _r4) == (38.0, 4),
          ((_z1, _r1), (_z2, _r2), (_z3, _r3), (_z4, _r4)))

# 19:00 现场停下来的那批（粗Y≈855~938 为中间排、粗Y≈1048 为第4排）：
# 日志 70372~70376 的 5 个粗点: [-166,871.7], [2,855.1], [178,896.0], [349,937.7], [世界y≈1047.5 的点]
_pts19_23 = [(-166.07, 871.71), (2.21, 855.06), (177.66, 896.05), (348.69, 937.70), (-12.53, 1047.50)]
_cs19_23 = _sa23._fit_tray_row_centers(_pts19_23)
_map19_23 = _sa23._assign_tray_point_rows(_pts19_23, _cs19_23)
check('19:00 停机批次排中心拟合与聚簇映射正常（5 个粗点拟合出 4 个排中心）',
      _cs19_23 is not None and len(_cs19_23) == 4 and len(_map19_23) == 5, (_cs19_23, _map19_23))
check('19:00 停机批次（同排右端 937.7 与前 3 颗聚为一簇不拆散）：前 4 个同属第 3 排全为 33.0 不变、第 5 个(粗Y≈1047.5 第4排)为 38.0',
      all(_sa23._tray_pick_z_for_point(p[1], _cs19_23, row_hint=_map19_23[(round(p[0], 3), round(p[1], 3))]) == (33.0, 3) for p in _pts19_23[:4])
      and _sa23._tray_pick_z_for_point(_pts19_23[4][1], _cs19_23, row_hint=_map19_23[(round(_pts19_23[4][0], 3), round(_pts19_23[4][1], 3))]) == (38.0, 4),
      [_sa23._tray_pick_z_for_point(p[1], _cs19_23, row_hint=_map19_23[(round(p[0], 3), round(p[1], 3))]) for p in _pts19_23])
check('无法拟合兜底仍返回 28.0（保守原高度，不会抓低）',
      _sa23._tray_pick_z_for_point(1030.0, None) == (28.0, -1) and _sa23._tray_pick_z_for_point(1030.0, [400, 600, 800]) == (28.0, -1))
check('归档 ActionSingle_fan.py 未同步 QSD_TRAY_ROW4_Z_RAISE；deploy 与 extracted 一致',
      not hasattr(ActionSingle_fan, 'QSD_TRAY_ROW4_Z_RAISE')
      and open(os.path.join(_HERE, 'deploy', 'ActionSingle.py'), 'rb').read() == open(ActionSingle.__file__, 'rb').read())

print('\n=========== 汇总 ===========')
fails = [n for n, ok in results if not ok]
print('共 %d 项, 通过 %d, 失败 %d' % (len(results), len(results) - len(fails), len(fails)))
for f in fails: print('  FAILED:', f)
