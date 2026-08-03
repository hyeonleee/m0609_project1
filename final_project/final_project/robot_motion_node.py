import rclpy
from rclpy.executors import MultiThreadedExecutor
import DR_init
import time
import threading
import sys
import os
import firebase_admin
from firebase_admin import credentials, db

# ---------------------------------------------------------
# 1. Firebase 및 제어 변수 설정
# ---------------------------------------------------------
SERVICE_ACCOUNT_KEY_PATH = "/home/woojae/cobot_ws/src/final_project/config/projectb-2-firebase-adminsdk-fbsvc-1038d62216.json"
DATABASE_URL = "https://projectb-2-default-rtdb.asia-southeast1.firebasedatabase.app"

if not firebase_admin._apps:
    cred = credentials.Certificate(SERVICE_ACCOUNT_KEY_PATH)
    firebase_admin.initialize_app(cred, {'databaseURL': DATABASE_URL})

RESUME_EVENT = threading.Event()
RESUME_EVENT.set()
TARGET_SCENARIO = None 
NEED_RESTART = False
LAST_LOG_TIME = 0

class RestartException(Exception): pass

# [제어] 리스너 (Firebase 명령 수신)
def control_listener(event):
    global TARGET_SCENARIO, NEED_RESTART
    cmd = event.data
    
    if cmd == "start_p1":
        print("\n>>> [UI] START TRIM 1 (RESET)")
        TARGET_SCENARIO = "P1"; NEED_RESTART = True; RESUME_EVENT.set()
    elif cmd == "start_p2":
        print("\n>>> [UI] START TRIM 2 (RESET)")
        TARGET_SCENARIO = "P2"; NEED_RESTART = True; RESUME_EVENT.set()
    elif cmd == "start_p3":
        print("\n>>> [UI] START TRIM 3 (RESET - DIRECT INSERT)")
        TARGET_SCENARIO = "P3"; NEED_RESTART = True; RESUME_EVENT.set()
    elif cmd == "stop":
        print("\n>>> [UI] STOP (PAUSE)"); RESUME_EVENT.clear()
    elif cmd == "resume":
        print("\n>>> [UI] RESUME"); RESUME_EVENT.set()
    elif cmd == "restart":
        print("\n>>> [UI] RESTART (HOME)"); TARGET_SCENARIO = None; NEED_RESTART = True; RESUME_EVENT.set()

# 리스너 등록
db.reference('/robot_control').listen(control_listener)

# ---------------------------------------------------------
# 2. 수동 로그 입력 (터미널 감시)
# ---------------------------------------------------------
def send_manual_log(status, note=""):
    try:
        ref = db.reference('/assembly_history') 
        new_log = {
            'step': f"MANUAL_{status}", 
            'depth': 0.0,
            'timestamp': time.time(),
            'note': note
        }
        ref.push(new_log)
        print(f"\n>>> [SYSTEM] 수동 로그 전송 완료: {status}")
    except Exception as e:
        print(f"\n>>> [ERROR] 로그 전송 실패: {e}")

def input_monitor():
    """터미널 입력을 감시하는 별도 쓰레드 (fail/success 입력용)"""
    print("\n[INFO] 터미널에 'fail' 또는 'success' 입력 시 로그가 전송됩니다.")
    while True:
        try:
            user_input = sys.stdin.readline().strip()
            if user_input == "fail":
                send_manual_log("FAIL", "User Manual Report")
            elif user_input == "success":
                send_manual_log("SUCCESS", "User Manual Report")
        except:
            time.sleep(1)

# ---------------------------------------------------------
# 3. 로봇 설정
# ---------------------------------------------------------
ROBOT_ID = "dsr01"; ROBOT_MODEL = "m0609"
ROBOT_TOOL = "Tool Weight"; ROBOT_TCP = "GripperDA_v1"
DR_init.__dsr__id = ROBOT_ID; DR_init.__dsr__model = ROBOT_MODEL

# ---------------------------------------------------------
# 4. 유틸리티 함수 (핵심 제어 로직)
# ---------------------------------------------------------
def check_ui_signal():
    global NEED_RESTART
    if NEED_RESTART: 
        NEED_RESTART = False
        raise RestartException()
    
    if not RESUME_EVENT.is_set():
        print(">>> [PAUSED] Stopping Robot & Waiting...", end="\r")
        try:
            from DSR_ROBOT2 import stop
            stop(2) # DR_QSTOP
        except: pass

        RESUME_EVENT.wait() 
        print(">>> [RESUMED] Continuing...           ")
        
        if NEED_RESTART: 
            NEED_RESTART = False
            raise RestartException()

def log_realtime_z(step_name, z_val):
    global LAST_LOG_TIME
    if time.time() - LAST_LOG_TIME > 0.1:
        try: db.reference('/realtime_status').set({'step': step_name, 'z_depth': round(z_val, 2), 'timestamp': time.time()})
        except: pass
        LAST_LOG_TIME = time.time()

def log_result(step_name, final_depth):
    try: db.reference('/assembly_history').push({'step': step_name, 'depth': round(final_depth, 4), 'timestamp': time.time()})
    except: pass

def initialize_robot():
    from DSR_ROBOT2 import set_tool, set_tcp, wait
    print(f"Initializing {ROBOT_ID}...")
    time.sleep(1.0)
    try: set_tool(ROBOT_TOOL); set_tcp(ROBOT_TCP)
    except: pass
    print("Robot connection established.")
    wait(1.0)

def perform_task():
    global TARGET_SCENARIO
    from DSR_ROBOT2 import (
        movel, movej, amovel, wait, set_digital_output, set_velx, set_accx,
        task_compliance_ctrl, release_compliance_ctrl, check_force_condition,
        get_current_posj, get_current_posx, set_desired_force, release_force, amove_periodic,
        set_ref_coord # [중요] 좌표계 변경 함수
    )
    try: from DR_common2 import posx, posj
    except: from DSR_ROBOT2 import posx, posj
    try: from DSR_ROBOT2 import stop
    except ImportError:
        def stop(mode=None):
            try: movej(get_current_posj(), vel=100, acc=100)
            except: pass

    # =========================================================
    # [데이터] 좌표 설정
    # =========================================================
    J_READY = [0, 0, 90, 0, 90, 0]

    # P1
    P1_PICK = [[527.69, 165.51, 79.36, 138.74, 179.96, 136.36], [490.69, 165.51, 79.36, 138.74, 179.96, 136.36], [452.69, 165.51, 79.36, 138.74, 179.96, 136.36]]
    P1_PLACE = [[536.49, -43.53, 109.16, 138.65, 179.96, 138.27], [492.49, -43.53, 109.16, 138.65, 179.96, 138.27], [447.49, -43.53, 109.16, 138.65, 179.96, 138.27]]
    P1_FINAL = [[263.94, -44.97, -10.0, 0.0, 180.0, 0.0], [238.09, -44.97, -10.0, 0.0, 180.0, 0.0], [214.70, -44.57, -10.0, 0.0, 180.0, 0.0]]

    # P2
    P2_PICK = [[527.69, 123.51, 82.36, 138.74, 179.96, 136.36], [490.69, 123.51, 82.36, 138.74, 179.96, 136.36], [452.69, 123.51, 82.36, 138.74, 179.96, 136.36]]
    P2_PLACE = [[536.49, -88.53, 109.16, 138.65, 179.96, 138.27], [492.49, -88.53, 109.16, 138.65, 179.96, 138.27], [447.49, -88.53, 109.16, 138.65, 179.96, 138.27]]
    P2_FINAL = [[265.13, 6.50, -10.0, 0.0, 180.0, 0.0], [241.16, 5.80, -10.0, 0.0, 180.0, 0.0], [217.20, 5.90, -10.0, 0.0, 180.0, 0.0]]

    # P3
    PICK_ORI = [138.74, 179.96, 136.36]
    P3_PICK = [
        [527.69, 77.5, 82.68] + PICK_ORI,
        [490.69, 77.5, 82.68] + PICK_ORI,
        [452.69, 77.5, 82.68] + PICK_ORI
    ]
    P3_INSERT = [
        [262.94, -62.9, -10.0, 0.0, 180.0, 0.0],
        [238.09, -62.5, -10.0, 0.0, 180.0, 0.0],
        [214.70, -62.5, -10.0, 0.0, 180.0, 0.0]
    ]

    J_ALIGN = [-6.14, 24.01, 51.81, -45.06, 95.96, -14.52]
    DR_BASE=0; DR_AXIS_Z=2; REF_USER_102=103; DR_QSTOP=2; DR_FC_MOD_REL=1; DR_TOOL=1
    DO_GRIP=1; DO_RELEASE=2; Z_SAFE=80.0; Z_LIFT_RETR=100.0; STIFF=[3000.0, 3000.0, 500.0, 200.0, 200.0, 200.0]
    set_velx(200.0, 60.0); set_accx(800.0, 240.0)

    def grip(): set_digital_output(DO_GRIP, 1); set_digital_output(DO_RELEASE, 0); wait(0.5)
    def release(): set_digital_output(DO_GRIP, 0); set_digital_output(DO_RELEASE, 1); wait(0.5)
    def approach(p): t=list(p); t[2]+=Z_SAFE; movel(posx(t), ref=DR_BASE, mod=0)
    def retreat(): movel(posx([0,0,Z_SAFE,0,0,0]), ref=DR_BASE, mod=1)
    def move_to_home(): movej(J_READY, vel=60.0, acc=50.0)

    # ---------------------------------------------------------
    # 로직 1 (P1)
    # ---------------------------------------------------------
    def run_p1_assembly(recorded_list, idx):
        print(f"  [P1] Periodic Assembly {idx+1}")
        check_ui_signal()
        
        # [수정] proto1_insert_force.py 파라미터 적용 (힘 -50N, Extra Push 0.5mm)
        set_velx(40.0, 30.0); task_compliance_ctrl(stx=STIFF); wait(0.1)
        set_desired_force(fd=[0,0,-50.0,0,0,0], dir=[0,0,1,0,0,0], mod=DR_FC_MOD_REL)
        
        try: amove_periodic([0,0,0,0,0,15.0], 1.0, repeat=10, ref=DR_TOOL)
        except: pass
        wait(0.5)
        
        hit=0; detected=False
        while True:
            check_ui_signal() 
            try:
                cx = get_current_posx(ref=DR_BASE)
                if cx and len(cx[0]) >= 6: log_realtime_z(f"P1_ASM_{idx+1}", cx[0][2])
            except: pass
            
            if not check_force_condition(DR_AXIS_Z, 7.0): hit+=1
            else: hit=0
            if hit>=3: detected=True; break
            wait(0.01)
            
        stop(DR_QSTOP); release_force(); wait(0.5)
        
        if detected:
            print("    > Extra Push (0.5mm)")
            movel(posx([0,0,-0.5,0,0,0]), ref=DR_BASE, mod=1) # 0.5mm 꾹
            try:
                res = get_current_posx(ref=DR_BASE)
                recorded_list.append(res[0])
                log_result(f"P1_ASM_{idx+1}", res[0][2])
            except: pass
        
        release(); release_compliance_ctrl(); set_velx(200.0, 60.0); retreat()

    def run_p1_insert(saved, final, idx):
        print(f"  [P1] Force Insert {idx+1}")
        check_ui_signal()
        if not saved or len(saved) < 6: return
        t_ret=list(saved); t_ret[2]+=2.0; approach(t_ret); 
        
        check_ui_signal()
        movel(posx(t_ret), ref=DR_BASE); grip()
        movel(posx([0,0,Z_LIFT_RETR,0,0,0]), ref=DR_BASE, mod=1); movej(J_ALIGN, vel=60.0, acc=100.0)
        
        # 목표점 이동 (102번 좌표계)
        app=list(final); app[2]+=50.0; movel(posx(app), ref=REF_USER_102)
        movel(posx(final), ref=REF_USER_102, vel=30); release(); wait(0.5)
        
        # 허공 그립 준비
        movel(posx([0,0,20.0,0,0,0]), ref=REF_USER_102, mod=1); grip(); 
        
        # [수정됨] 힘 제어 체결 (proto1_insert_force.py 로직)
        print("    > Force Control Insert")
        set_ref_coord(REF_USER_102) # 중요: 좌표계 변경
        task_compliance_ctrl(stx=[500, 500, 1000, 100, 100, 100]) # Soft XY, Hard Z
        wait(0.1)
        
        set_desired_force(fd=[0.0, 0.0, -30.0, 0.0, 0.0, 0.0], dir=[0, 0, 1, 0, 0, 0], mod=DR_FC_MOD_REL)
        
        # 5초간 누르기 & 그래프 전송
        t_start = time.time()
        while time.time() - t_start < 5.0:
            check_ui_signal()
            wait(0.01)
            try:
                cx = get_current_posx(ref=REF_USER_102)
                if cx: log_realtime_z(f"P1_INS_{idx+1}", cx[0][2])
            except: pass
            
        release_force()
        stop(DR_QSTOP)
        release_compliance_ctrl()
        set_ref_coord(DR_BASE) # 중요: 좌표계 복구
        
        # 결과 기록
        try:
            cx = get_current_posx(ref=REF_USER_102)
            if cx: log_result(f"P1_INS_{idx+1}", cx[0][2])
        except: pass
        
        movel(posx([0,0,150.0,0,0,0]), ref=REF_USER_102, mod=1); set_velx(200.0); release()

    # ---------------------------------------------------------
    # 로직 2 (P2)
    # ---------------------------------------------------------
    def run_p2_assembly(recorded_list, idx):
        print(f"  [P2] Simple Assembly {idx+1}")
        check_ui_signal()
        set_velx(20.0, 15.0); task_compliance_ctrl(stx=STIFF); wait(0.1)
        
        # 하강
        amovel(posx([0,0,-120.0,0,0,0]), ref=DR_BASE, mod=1); wait(0.1)
        
        hit=0; detected=False
        while True:
            check_ui_signal()
            try:
                cx = get_current_posx(ref=DR_BASE)
                if cx: log_realtime_z(f"P2_ASM_{idx+1}", cx[0][2])
            except: pass
            
            if not check_force_condition(DR_AXIS_Z, 7.0): hit+=1
            else: hit=0
            if hit>=2: stop(DR_QSTOP); detected=True; break
            wait(0.01)
        
        wait(0.5)
        if detected:
            try:
                res = get_current_posx(ref=DR_BASE)
                recorded_list.append(res[0])
                log_result(f"P2_ASM_{idx+1}", res[0][2])
            except: pass 
            
        release(); release_compliance_ctrl(); set_velx(200.0, 60.0); retreat()

    def run_p2_insert(saved, final, idx):
        print(f"  [P2] Force Insert {idx+1}")
        check_ui_signal()
        if not saved or len(saved) < 6: return
        t_ret=list(saved); t_ret[2]+=2.0; approach(t_ret); 
        
        movel(posx(t_ret), ref=DR_BASE); grip()
        movel(posx([0,0,Z_LIFT_RETR,0,0,0]), ref=DR_BASE, mod=1); movej(J_ALIGN, vel=60.0, acc=100.0)
        
        app=list(final); app[2]+=50.0; movel(posx(app), ref=REF_USER_102)
        movel(posx(final), ref=REF_USER_102, vel=20); release(); wait(0.5)
        
        movel(posx([0,0,20.0,0,0,0]), ref=REF_USER_102, mod=1); grip(); 
        
        # [수정됨] 힘 제어 체결 (proto2_insert_force.py 로직)
        print("    > Force Control Insert")
        set_ref_coord(REF_USER_102)
        task_compliance_ctrl(stx=[500, 500, 1000, 100, 100, 100])
        wait(0.1)
        set_desired_force(fd=[0.0, 0.0, -20.0, 0.0, 0.0, 0.0], dir=[0, 0, 1, 0, 0, 0], mod=DR_FC_MOD_REL)
        
        t_start = time.time()
        while time.time() - t_start < 5.0:
            check_ui_signal()
            wait(0.01)
            try:
                cx = get_current_posx(ref=REF_USER_102)
                if cx: log_realtime_z(f"P2_INS_{idx+1}", cx[0][2])
            except: pass

        release_force(); stop(DR_QSTOP)
        release_compliance_ctrl(); set_ref_coord(DR_BASE)
        
        try:
            cx = get_current_posx(ref=REF_USER_102)
            if cx: log_result(f"P2_INS_{idx+1}", cx[0][2])
        except: pass
        
        movel(posx([0,0,150.0,0,0,0]), ref=REF_USER_102, mod=1); set_velx(200.0); release()

    # ---------------------------------------------------------
    # 로직 3 (P3)
    # ---------------------------------------------------------
    def run_p3_task(idx):
        print(f"  [P3] Direct Insert {idx+1}")
        
        # Pick & Align
        check_ui_signal()
        approach(P3_PICK[idx])
        movel(posx(P3_PICK[idx]), ref=DR_BASE, mod=0); grip(); retreat()
        movej(J_ALIGN, vel=60.0, acc=100.0)

        # Insert Approach
        target = P3_INSERT[idx]
        app = list(target); app[2]+=50.0
        movel(posx(app), ref=REF_USER_102)
        
        # Place & Air Grip
        movel(posx(target), ref=REF_USER_102, vel=30, acc=60)
        release(); wait(0.5)
        
        movel(posx([0,0,20.0,0,0,0]), ref=REF_USER_102, mod=1)
        grip()

        # [수정됨] Force Push
        print("    > Force Control Push")
        set_ref_coord(REF_USER_102)
        task_compliance_ctrl(stx=[500, 500, 1000, 100, 100, 100])
        wait(0.1)
        set_desired_force(fd=[0.0, 0.0, -40.0, 0.0, 0.0, 0.0], dir=[0, 0, 1, 0, 0, 0], mod=DR_FC_MOD_REL)
        
        t_start = time.time()
        while time.time() - t_start < 5.0:
            check_ui_signal()
            wait(0.01)
            try:
                cx = get_current_posx(ref=REF_USER_102)
                if cx: log_realtime_z(f"P3_INS_{idx+1}", cx[0][2])
            except: pass
        
        release_force(); stop(DR_QSTOP)
        release_compliance_ctrl(); set_ref_coord(DR_BASE)
        
        try:
            cx = get_current_posx(ref=REF_USER_102)
            if cx: log_result(f"P3_INS_{idx+1}", cx[0][2])
        except: pass

        set_velx(200.0); movel(posx([0,0,100.0,0,0,0]), ref=REF_USER_102, mod=1)
        release()

    # =========================================================
    # 메인 루프
    # =========================================================
    move_to_home()
    
    while True:
        try:
            if TARGET_SCENARIO is None:
                db.reference('/robot_status').set("IDLE")
                time.sleep(0.5)
                continue

            print(f"\n=== STARTING {TARGET_SCENARIO} TASK ===")
            db.reference('/robot_status').set(f"RUNNING_{TARGET_SCENARIO}")
            release()
            move_to_home()
            
            rec_pos = []

            if TARGET_SCENARIO == "P1":
                for i in range(3):
                    check_ui_signal()
                    approach(P1_PICK[i]); movel(posx(P1_PICK[i]), ref=DR_BASE); grip(); retreat()
                    approach(P1_PLACE[i]); movel(posx(P1_PLACE[i]), ref=DR_BASE)
                    run_p1_assembly(rec_pos, i)
                for i, saved in enumerate(rec_pos):
                    check_ui_signal()
                    run_p1_insert(saved, P1_FINAL[i], i)
            
            elif TARGET_SCENARIO == "P2":
                for i in range(3):
                    check_ui_signal()
                    approach(P2_PICK[i]); movel(posx(P2_PICK[i]), ref=DR_BASE); grip(); retreat()
                    approach(P2_PLACE[i]); movel(posx(P2_PLACE[i]), ref=DR_BASE)
                    run_p2_assembly(rec_pos, i)
                for i, saved in enumerate(rec_pos):
                    check_ui_signal()
                    run_p2_insert(saved, P2_FINAL[i], i)

            elif TARGET_SCENARIO == "P3":
                for i in range(3):
                    check_ui_signal()
                    run_p3_task(i)

            print(f"=== {TARGET_SCENARIO} FINISHED ===")
            db.reference('/robot_status').set("FINISHED")
            move_to_home() 
            TARGET_SCENARIO = None
            time.sleep(2.0)

        except RestartException:
            print("\n!!! RESETTING SYSTEM (GOING HOME) !!!")
            try: stop(); release_compliance_ctrl(); release()
            except: pass
            try: move_to_home()
            except: pass
            if NEED_RESTART: TARGET_SCENARIO = None
            time.sleep(1.0)
            continue

def robot_thread_function(node):
    try: initialize_robot(); perform_task()
    except Exception as e: print(f"Error: {e}")
    finally: sys.exit(0)

def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node("merged_robot_controller", namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    
    t_robot = threading.Thread(target=robot_thread_function, args=(node,), daemon=True)
    t_robot.start()

    t_input = threading.Thread(target=input_monitor, daemon=True)
    t_input.start()

    try: executor.spin()
    except: pass 
    finally: rclpy.shutdown()

if __name__ == "__main__":
    main()



# import rclpy
# from rclpy.executors import MultiThreadedExecutor
# import DR_init
# import time
# import threading
# import sys
# import os
# import firebase_admin
# from firebase_admin import credentials, db

# # ---------------------------------------------------------
# # 1. Firebase 및 제어 변수 설정
# # ---------------------------------------------------------
# SERVICE_ACCOUNT_KEY_PATH = "/home/woojae/cobot_ws/src/final_project/config/projectb-2-firebase-adminsdk-fbsvc-1038d62216.json"
# DATABASE_URL = "https://projectb-2-default-rtdb.asia-southeast1.firebasedatabase.app"

# if not firebase_admin._apps:
#     cred = credentials.Certificate(SERVICE_ACCOUNT_KEY_PATH)
#     firebase_admin.initialize_app(cred, {'databaseURL': DATABASE_URL})

# RESUME_EVENT = threading.Event()
# RESUME_EVENT.set()
# TARGET_SCENARIO = None 
# NEED_RESTART = False
# LAST_LOG_TIME = 0

# class RestartException(Exception): pass

# # [제어] 리스너 (Firebase 명령 수신)
# def control_listener(event):
#     global TARGET_SCENARIO, NEED_RESTART
#     cmd = event.data
    
#     if cmd == "start_p1":
#         print("\n>>> [UI] START TRIM 1 (RESET)")
#         TARGET_SCENARIO = "P1"; NEED_RESTART = True; RESUME_EVENT.set()
#     elif cmd == "start_p2":
#         print("\n>>> [UI] START TRIM 2 (RESET)")
#         TARGET_SCENARIO = "P2"; NEED_RESTART = True; RESUME_EVENT.set()
#     elif cmd == "start_p3":
#         print("\n>>> [UI] START TRIM 3 (RESET - DIRECT INSERT)")
#         TARGET_SCENARIO = "P3"; NEED_RESTART = True; RESUME_EVENT.set()
#     elif cmd == "stop":
#         print("\n>>> [UI] STOP (PAUSE)"); RESUME_EVENT.clear()
#     elif cmd == "resume":
#         print("\n>>> [UI] RESUME"); RESUME_EVENT.set()
#     elif cmd == "restart":
#         print("\n>>> [UI] RESTART (HOME)"); TARGET_SCENARIO = None; NEED_RESTART = True; RESUME_EVENT.set()

# # 리스너 등록
# db.reference('/robot_control').listen(control_listener)

# # ---------------------------------------------------------
# # 2. [기능 추가] 수동 로그 입력 (터미널 감시)
# # ---------------------------------------------------------
# def send_manual_log(status, note=""):
#     try:
#         ref = db.reference('/assembly_history') 
#         new_log = {
#             'step': f"MANUAL_{status}", # 대시보드에서 인식할 태그
#             'depth': 0.0,
#             'timestamp': time.time(),
#             'note': note
#         }
#         ref.push(new_log)
#         print(f"\n>>> [SYSTEM] 수동 로그 전송 완료: {status}")
#     except Exception as e:
#         print(f"\n>>> [ERROR] 로그 전송 실패: {e}")

# def input_monitor():
#     """터미널 입력을 감시하는 별도 쓰레드 (fail/success 입력용)"""
#     print("\n[INFO] 터미널에 'fail' 또는 'success' 입력 시 로그가 전송됩니다.")
#     while True:
#         try:
#             # sys.stdin.readline()은 블로킹 함수이지만 쓰레드라 괜찮음
#             user_input = sys.stdin.readline().strip()
#             if user_input == "fail":
#                 send_manual_log("FAIL", "User Manual Report")
#             elif user_input == "success":
#                 send_manual_log("SUCCESS", "User Manual Report")
#         except:
#             time.sleep(1)

# # ---------------------------------------------------------
# # 3. 로봇 설정
# # ---------------------------------------------------------
# ROBOT_ID = "dsr01"; ROBOT_MODEL = "m0609"
# ROBOT_TOOL = "Tool Weight"; ROBOT_TCP = "GripperDA_v1"
# DR_init.__dsr__id = ROBOT_ID; DR_init.__dsr__model = ROBOT_MODEL

# # ---------------------------------------------------------
# # 4. 유틸리티 함수 (핵심 제어 로직)
# # ---------------------------------------------------------
# def check_ui_signal():
#     """
#     [수정됨] 멈춤 신호 확인, 재시작 처리, 물리적 로봇 정지 포함
#     """
#     global NEED_RESTART
    
#     # 1. 재시작 플래그가 있으면 즉시 예외 발생 (작업 취소)
#     if NEED_RESTART: 
#         NEED_RESTART = False
#         raise RestartException()
    
#     # 2. 일시 정지(Stop) 신호가 켜져 있는지 확인
#     if not RESUME_EVENT.is_set():
#         print(">>> [PAUSED] Stopping Robot & Waiting...", end="\r")
        
#         # [중요] 비틀기(Periodic) 등 진행 중인 로봇 동작 강제 정지
#         try:
#             from DSR_ROBOT2 import stop
#             stop(2) # DR_QSTOP (Quick Stop)
#         except:
#             pass

#         # 파이썬 코드 대기 (여기서 멈춤)
#         RESUME_EVENT.wait() 
#         print(">>> [RESUMED] Continuing...           ")
        
#         # 깨어난 후 리셋 신호가 들어왔는지 다시 확인
#         if NEED_RESTART: 
#             NEED_RESTART = False
#             raise RestartException()

# def log_realtime_z(step_name, z_val):
#     global LAST_LOG_TIME
#     if time.time() - LAST_LOG_TIME > 0.1:
#         try: db.reference('/realtime_status').set({'step': step_name, 'z_depth': round(z_val, 2), 'timestamp': time.time()})
#         except: pass
#         LAST_LOG_TIME = time.time()

# def log_result(step_name, final_depth):
#     try: db.reference('/assembly_history').push({'step': step_name, 'depth': round(final_depth, 4), 'timestamp': time.time()})
#     except: pass

# def initialize_robot():
#     from DSR_ROBOT2 import set_tool, set_tcp, wait
#     print(f"Initializing {ROBOT_ID}...")
#     time.sleep(1.0)
#     try: set_tool(ROBOT_TOOL); set_tcp(ROBOT_TCP)
#     except: pass
#     print("Robot connection established.")
#     wait(1.0)

# def perform_task():
#     global TARGET_SCENARIO
#     from DSR_ROBOT2 import (
#         movel, movej, amovel, wait, set_digital_output, set_velx, set_accx,
#         task_compliance_ctrl, release_compliance_ctrl, check_force_condition,
#         get_current_posj, get_current_posx, set_desired_force, release_force, amove_periodic
#     )
#     try: from DR_common2 import posx, posj
#     except: from DSR_ROBOT2 import posx, posj
#     try: from DSR_ROBOT2 import stop
#     except ImportError:
#         def stop(mode=None):
#             try: movej(get_current_posj(), vel=100, acc=100)
#             except: pass

#     # =========================================================
#     # [데이터] 좌표 설정
#     # =========================================================
#     # [기능 추가] 홈 포지션 (JReady)
#     J_READY = [0, 0, 90, 0, 90, 0]

#     # P1
#     P1_PICK = [[527.69, 165.51, 79.36, 138.74, 179.96, 136.36], [490.69, 165.51, 79.36, 138.74, 179.96, 136.36], [452.69, 165.51, 79.36, 138.74, 179.96, 136.36]]
#     P1_PLACE = [[536.49, -43.53, 109.16, 138.65, 179.96, 138.27], [492.49, -43.53, 109.16, 138.65, 179.96, 138.27], [447.49, -43.53, 109.16, 138.65, 179.96, 138.27]]
#     P1_FINAL = [[263.94, -42.97, -10.0, 0.0, 180.0, 0.0], [238.09, -42.97, -10.0, 0.0, 180.0, 0.0], [214.70, -42.57, -10.0, 0.0, 180.0, 0.0]]

#     # P2
#     P2_PICK = [[527.69, 123.51, 82.36, 138.74, 179.96, 136.36], [490.69, 123.51, 82.36, 138.74, 179.96, 136.36], [452.69, 123.51, 82.36, 138.74, 179.96, 136.36]]
#     P2_PLACE = [[536.49, -88.53, 109.16, 138.65, 179.96, 138.27], [492.49, -88.53, 109.16, 138.65, 179.96, 138.27], [447.49, -88.53, 109.16, 138.65, 179.96, 138.27]]
#     P2_FINAL = [[265.83, 6.50, -10.0, 0.0, 180.0, 0.0], [241.76, 5.80, -10.0, 0.0, 180.0, 0.0], [217.70, 5.90, -10.0, 0.0, 180.0, 0.0]]

#     # P3
#     PICK_ORI = [138.74, 179.96, 136.36]
#     P3_PICK = [
#         [527.69, 77.5, 82.68] + PICK_ORI,
#         [490.69, 77.5, 82.68] + PICK_ORI,
#         [452.69, 77.5, 82.68] + PICK_ORI
#     ]
#     P3_INSERT = [
#         [262.94, -62.9, -10.0, 0.0, 180.0, 0.0],
#         [238.09, -62.5, -10.0, 0.0, 180.0, 0.0],
#         [214.70, -62.5, -10.0, 0.0, 180.0, 0.0]
#     ]

#     # 공통 설정
#     J_ALIGN = [-6.14, 24.01, 51.81, -45.06, 95.96, -14.52]
#     DR_BASE=0; DR_AXIS_Z=2; REF_USER_102=103; DR_QSTOP=2; DR_FC_MOD_REL=1; DR_TOOL=1
#     DO_GRIP=1; DO_RELEASE=2; Z_SAFE=80.0; Z_LIFT_RETR=100.0; STIFF=[3000.0, 3000.0, 800.0, 200.0, 200.0, 200.0]
#     set_velx(200.0, 60.0); set_accx(800.0, 240.0)

#     # 로컬 유틸 함수
#     def grip(): set_digital_output(DO_GRIP, 1); set_digital_output(DO_RELEASE, 0); wait(0.5)
#     def release(): set_digital_output(DO_GRIP, 0); set_digital_output(DO_RELEASE, 1); wait(0.5)
#     def approach(p): t=list(p); t[2]+=Z_SAFE; movel(posx(t), ref=DR_BASE, mod=0)
#     def retreat(): movel(posx([0,0,Z_SAFE,0,0,0]), ref=DR_BASE, mod=1)
    
#     # [기능 추가] 홈으로 이동하는 함수
#     def move_to_home():
#         print(">>> Moving to HOME (JReady)...")
#         movej(J_READY, vel=60.0, acc=50.0)

#     # ---------------------------------------------------------
#     # 로직 1 (P1)
#     # ---------------------------------------------------------
#     def run_p1_assembly(recorded_list, idx):
#         print(f"  [P1] Periodic Assembly {idx+1}")
#         check_ui_signal() # 검문소 (시작 전)
        
#         set_velx(30.0, 20.0); task_compliance_ctrl(stx=STIFF); wait(0.1)
#         set_desired_force(fd=[0,0,-50.0,0,0,0], dir=[0,0,1,0,0,0], mod=DR_FC_MOD_REL)
        
#         try: amove_periodic([0,0,0,0,0,15.0], 1.0, repeat=10, ref=DR_TOOL)
#         except: pass
#         wait(0.5)
        
#         hit=0; detected=False
#         while True:
#             check_ui_signal() # 검문소 (비틀기 중 멈춤 가능)
#             try:
#                 cx = get_current_posx(ref=DR_BASE)
#                 if cx and len(cx[0]) >= 6: log_realtime_z(f"P1_ASM_{idx+1}", cx[0][2])
#             except: pass
#             if not check_force_condition(DR_AXIS_Z, 7.0): hit+=1
#             else: hit=0
#             if hit>=3: detected=True; break
#             wait(0.01)
            
#         stop(DR_QSTOP); release_force(); wait(0.5)
#         check_ui_signal() # 검문소 (완료 후)
        
#         if detected:
#             movel(posx([0,0,-0.5,0,0,0]), ref=DR_BASE, mod=1)
#             try:
#                 res = get_current_posx(ref=DR_BASE)
#                 recorded_list.append(res[0])
#                 log_result(f"P1_ASM_{idx+1}", res[0][2])
#             except: pass
#         release(); release_compliance_ctrl(); set_velx(200.0, 60.0); retreat()

#     def run_p1_insert(saved, final, idx):
#         print(f"  [P1] Insert {idx+1}")
#         check_ui_signal()
#         if not saved or len(saved) < 6: return
#         t_ret=list(saved); t_ret[2]+=2.0; approach(t_ret); 
        
#         check_ui_signal()
#         movel(posx(t_ret), ref=DR_BASE); grip()
        
#         check_ui_signal()
#         movel(posx([0,0,Z_LIFT_RETR,0,0,0]), ref=DR_BASE, mod=1); movej(J_ALIGN, vel=60.0, acc=100.0)
        
#         app=list(final); app[2]+=50.0; movel(posx(app), ref=REF_USER_102)
        
#         check_ui_signal()
#         movel(posx(final), ref=REF_USER_102, vel=30); release(); wait(0.5)
        
#         check_ui_signal()
#         movel(posx([0,0,20.0,0,0,0]), ref=REF_USER_102, mod=1); grip(); 
#         release_compliance_ctrl(); set_velx(40.0)
#         amovel(posx([0,0,-30.0,0,0,0]), ref=REF_USER_102, mod=1)
        
#         for _ in range(20): 
#             check_ui_signal(); wait(0.1) # 루프 내 검문소
#             try:
#                 cx = get_current_posx(ref=REF_USER_102)
#                 if cx and len(cx[0])>=3: log_realtime_z(f"P1_INS_{idx+1}", cx[0][2])
#             except: pass
#         try:
#             cx = get_current_posx(ref=REF_USER_102)
#             if cx: log_result(f"P1_INS_{idx+1}", cx[0][2])
#         except: pass
#         movel(posx([0,0,150.0,0,0,0]), ref=REF_USER_102, mod=1); set_velx(200.0); release()

#     # ---------------------------------------------------------
#     # 로직 2 (P2)
#     # ---------------------------------------------------------
#     def run_p2_assembly(recorded_list, idx):
#         print(f"  [P2] Simple Assembly {idx+1}")
#         check_ui_signal()
#         set_velx(20.0, 20.0); task_compliance_ctrl(stx=STIFF); wait(0.1)
#         amovel(posx([0,0,-120.0,0,0,0]), ref=DR_BASE, mod=1); wait(0.1)
        
#         hit=0; detected=False
#         while True:
#             check_ui_signal() # 검문소
#             try:
#                 cx = get_current_posx(ref=DR_BASE)
#                 if cx and len(cx[0]) >= 6: log_realtime_z(f"P2_ASM_{idx+1}", cx[0][2])
#             except: pass
#             if not check_force_condition(DR_AXIS_Z, 7.0): hit+=1
#             else: hit=0
#             if hit>=3: stop(DR_QSTOP); detected=True; break
#             wait(0.01)
#         wait(0.5)
        
#         check_ui_signal()
#         if detected:
#             try:
#                 res = get_current_posx(ref=DR_BASE)
#                 recorded_list.append(res[0])
#                 log_result(f"P2_ASM_{idx+1}", res[0][2])
#             except: pass 
#         release(); release_compliance_ctrl(); set_velx(200.0, 60.0); retreat()

#     def run_p2_insert(saved, final, idx):
#         print(f"  [P2] Insert {idx+1}")
#         check_ui_signal()
#         if not saved or len(saved) < 6: return
#         t_ret=list(saved); t_ret[2]+=2.0; approach(t_ret); 
        
#         check_ui_signal()
#         movel(posx(t_ret), ref=DR_BASE); grip()
#         check_ui_signal()
#         movel(posx([0,0,Z_LIFT_RETR,0,0,0]), ref=DR_BASE, mod=1); movej(J_ALIGN, vel=60.0, acc=100.0)
        
#         app=list(final); app[2]+=50.0; movel(posx(app), ref=REF_USER_102)
#         check_ui_signal()
#         movel(posx(final), ref=REF_USER_102, vel=20); release(); wait(0.5)
        
#         movel(posx([0,0,20.0,0,0,0]), ref=REF_USER_102, mod=1); grip(); 
#         release_compliance_ctrl(); set_velx(30.0)
#         amovel(posx([0,0,-20.0,0,0,0]), ref=REF_USER_102, mod=1)
        
#         for _ in range(20): 
#             check_ui_signal(); wait(0.1)
#             try:
#                 cx = get_current_posx(ref=REF_USER_102)
#                 if cx and len(cx[0])>=3: log_realtime_z(f"P2_INS_{idx+1}", cx[0][2])
#             except: pass
#         try:
#             cx = get_current_posx(ref=REF_USER_102)
#             if cx: log_result(f"P2_INS_{idx+1}", cx[0][2])
#         except: pass
#         movel(posx([0,0,150.0,0,0,0]), ref=REF_USER_102, mod=1); set_velx(200.0); release()

#     # ---------------------------------------------------------
#     # 로직 3 (P3) - [NEW] 즉시 체결
#     # ---------------------------------------------------------
#     def run_p3_task(idx):
#         print(f"  [P3] Direct Insert {idx+1}")
        
#         # 1. Pick
#         check_ui_signal()
#         print("    > Pick Approach")
#         approach(P3_PICK[idx])
        
#         check_ui_signal()
#         movel(posx(P3_PICK[idx]), ref=DR_BASE, mod=0)
#         grip()
#         retreat()

#         # 2. Align
#         check_ui_signal()
#         print("    > Aligning")
#         movej(J_ALIGN, vel=60.0, acc=100.0)

#         # 3. Insert Approach
#         target = P3_INSERT[idx]
#         app = list(target); app[2]+=50.0
#         print("    > Moving to Insert Point")
#         movel(posx(app), ref=REF_USER_102)
        
#         # 4. Place & Air Grip
#         check_ui_signal()
#         movel(posx(target), ref=REF_USER_102, vel=30, acc=60)
#         release(); wait(0.5)
        
#         print("    > Air Grip & Push")
#         movel(posx([0,0,20.0,0,0,0]), ref=REF_USER_102, mod=1)
#         grip()

#         # 5. Push
#         check_ui_signal()
#         release_compliance_ctrl(); set_velx(30.0, 20.0)
#         amovel(posx([0,0,-30.0,0,0,0]), ref=REF_USER_102, mod=1)
        
#         for _ in range(30):
#             check_ui_signal()
#             wait(0.1)
#             try:
#                 cx = get_current_posx(ref=REF_USER_102)
#                 if cx and len(cx[0])>=3: log_realtime_z(f"P3_INS_{idx+1}", cx[0][2])
#             except: pass
        
#         try:
#             cx = get_current_posx(ref=REF_USER_102)
#             if cx: log_result(f"P3_INS_{idx+1}", cx[0][2])
#         except: pass

#         # 6. 회수
#         print("    > Retracting")
#         set_velx(200.0); movel(posx([0,0,100.0,0,0,0]), ref=REF_USER_102, mod=1)
#         release()

#     # =========================================================
#     # 메인 루프
#     # =========================================================
#     # [기능 추가] 시작 시 무조건 홈으로 이동
#     move_to_home()
    
#     while True:
#         try:
#             if TARGET_SCENARIO is None:
#                 db.reference('/robot_status').set("IDLE")
#                 time.sleep(0.5)
#                 continue

#             print(f"\n=== STARTING {TARGET_SCENARIO} TASK ===")
#             db.reference('/robot_status').set(f"RUNNING_{TARGET_SCENARIO}")
#             release()
            
#             # [기능 추가] 작업 시작 직전에도 홈 위치 정렬 (안전)
#             move_to_home()
            
#             rec_pos = []

#             if TARGET_SCENARIO == "P1":
#                 for i in range(3):
#                     check_ui_signal()
#                     approach(P1_PICK[i]); 
#                     check_ui_signal();
#                     movel(posx(P1_PICK[i]), ref=DR_BASE); grip(); retreat()
#                     check_ui_signal();
#                     approach(P1_PLACE[i]); movel(posx(P1_PLACE[i]), ref=DR_BASE)
#                     run_p1_assembly(rec_pos, i)
#                 for i, saved in enumerate(rec_pos):
#                     check_ui_signal()
#                     run_p1_insert(saved, P1_FINAL[i], i)
            
#             elif TARGET_SCENARIO == "P2":
#                 for i in range(3):
#                     check_ui_signal()
#                     approach(P2_PICK[i]); 
#                     check_ui_signal();
#                     movel(posx(P2_PICK[i]), ref=DR_BASE); grip(); retreat()
#                     check_ui_signal();
#                     approach(P2_PLACE[i]); movel(posx(P2_PLACE[i]), ref=DR_BASE)
#                     run_p2_assembly(rec_pos, i)
#                 for i, saved in enumerate(rec_pos):
#                     check_ui_signal()
#                     run_p2_insert(saved, P2_FINAL[i], i)

#             elif TARGET_SCENARIO == "P3":
#                 for i in range(3):
#                     check_ui_signal()
#                     run_p3_task(i)

#             print(f"=== {TARGET_SCENARIO} FINISHED ===")
#             db.reference('/robot_status').set("FINISHED")
            
#             # 작업 완료 후 홈 이동 (원하시면 주석 해제)
#             move_to_home() 
            
#             TARGET_SCENARIO = None
#             time.sleep(2.0)

#         except RestartException:
#             print("\n!!! RESETTING SYSTEM (GOING HOME) !!!")
#             try: stop(); release_compliance_ctrl(); release()
#             except: pass
            
#             # [기능 추가] 리셋 발생 시 홈으로 복귀
#             try: move_to_home()
#             except: pass

#             if NEED_RESTART: TARGET_SCENARIO = None
#             time.sleep(1.0)
#             continue

# def robot_thread_function(node):
#     try: initialize_robot(); perform_task()
#     except Exception as e: print(f"Error: {e}")
#     finally: sys.exit(0)

# def main(args=None):
#     rclpy.init(args=args)
#     node = rclpy.create_node("merged_robot_controller", namespace=ROBOT_ID)
#     DR_init.__dsr__node = node
#     executor = MultiThreadedExecutor()
#     executor.add_node(node)
    
#     # 1. 로봇 제어 쓰레드 시작
#     t_robot = threading.Thread(target=robot_thread_function, args=(node,), daemon=True)
#     t_robot.start()

#     # 2. 수동 입력 감시 쓰레드 시작
#     t_input = threading.Thread(target=input_monitor, daemon=True)
#     t_input.start()

#     try: executor.spin()
#     except: pass 
#     finally: rclpy.shutdown()

# if __name__ == "__main__":
#     main()


