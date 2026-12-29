"""Single-terminal supervisor. The existing operator actions own ROS services."""
import fcntl
import os
from pathlib import Path
import select
import signal
import subprocess as sp
import sys
import termios
import time

"""Keep the child tty alive while a closed V18 window drains its own session."""
import re
import errno
import pty
import tty

# Filter only the operator display. The ROS logger retains diagnostics.
_ansi = re.compile(r'\x1b\[[0-9;]*m')
_ros = re.compile(r'^(?:\[[^\]]+\]\s+)?\[(INFO|WARN|WARNING|ERROR|FATAL|DEBUG)\]\s*(?:\[[\d.]+\]\s*)?(?:\[([^\]]+)\]:\s*)?(.*)$')

def display_line(line, *, closing=False):
    text = _ansi.sub('', line).strip()
    if not text or text.startswith(('[检查通过]', '[原启动入口已加载有线配置]', 'PICO https://192.168.1.114:8012/')):
        return ''
    m = _ros.match(text)
    if not m:
        return text
    level, node, msg = m.groups()
    if node == 'launch' and level in ('WARN','WARNING') and msg == 'user interrupted with ctrl-c (SIGINT)':
        return '' if closing else '【中断】ROS 启动器收到退出信号 SIGINT。'
    if level in ('ERROR','FATAL'):
        return '【故障】'+(node+' ' if node else '')+msg
    if msg.startswith('【'):
        # Raw diagnostic codes remain in the ROS log. Keep unknown codes visible.
        if '控制状态发生异常' not in msg:
            msg = re.sub(r'\s+\[(?:VR|DEXBOT2)_[A-Z0-9_]+(?::(?:left|right))?\]', '', msg)
        return msg
    if level in ('WARN','WARNING'):
        return '【提示】'+msg
    if msg.startswith('底盘 '):
        if msg.startswith(('底盘 等待使能回执','底盘 确认待机')):
            return ''
        return msg.rstrip()
    if re.search(r'故障|超时|停止|中断|失败|不可用|未确认|失效|错误|\b(?:error|fault|failed|timeout|fatal)\b',msg,re.I):
        return msg
    return ''

def relay_output(stream, action=None, closing=None):
    # Separate reader for launch output, outside all motion callbacks.
    with stream:
        for raw in stream:
            text = raw.decode('utf-8','replace')
            if action and action != '启动' and text.strip():
                record('orin', action + ' ' + text.strip())
            line = display_line(text, closing=closing is not None and closing.is_set())
            if line:
                say(line)

def window(role, run):
    if not os.isatty(0):
        return run()
    closing = False
    def close(*_):
        nonlocal closing
        closing = True
    for sig in (signal.SIGHUP,signal.SIGTERM,signal.SIGINT):
        signal.signal(sig,close)
    original = termios.tcgetattr(0)
    size = fcntl.ioctl(0, termios.TIOCGWINSZ, bytes(8))
    child, master = pty.fork()
    if not child:
        for sig in (signal.SIGHUP,signal.SIGTERM,signal.SIGINT):
            signal.signal(sig,signal.SIG_DFL)
        termios.tcsetattr(0,termios.TCSANOW,original)
        fcntl.ioctl(0,termios.TIOCSWINSZ,size)
        return run()
    def write(fd,data):
        while data:
            data=data[os.write(fd,data):]
    sent = False
    retry = None
    rc = 1
    try:
        try: tty.setraw(0,termios.TCSANOW)
        except termios.error: close()
        while True:
            pid,status=os.waitpid(child,os.WNOHANG)
            if pid:
                rc=os.waitstatus_to_exitcode(status)
                break
            if closing and not sent:
                # Deliver the same interrupt as Ctrl+C on the inner terminal.
                # Keep reading until RT/sudo has finished, even without a viewer.
                sent=True
                try:
                    if role=='s600':
                        retry=time.monotonic()+3.
                        write(master,b'\x03')
                    else: os.kill(child,signal.SIGTERM)
                except (OSError,ProcessLookupError):pass
            if retry is not None and time.monotonic()>=retry:
                retry=None
                try: os.kill(child,signal.SIGTERM)
                except ProcessLookupError: pass
            ready=select.select([master] if closing else [master,0],[],[],.1)[0]
            for fd in ready:
                try:
                    data=os.read(fd,8192)
                    if not data: close()
                    elif not closing: write(master if fd==0 else 1,data)
                except OSError as exc:
                    if exc.errno not in (errno.EIO,errno.EBADF,errno.EPIPE):raise
                    close()
            if master in ready and closing: time.sleep(.005)
    finally:
        os.close(master)
        try: termios.tcsetattr(0,termios.TCSANOW,original)
        except termios.error: pass
    return rc

def record(role,message):
    try:
        with open(Path.home()/('.v18-exit-'+role+'.log'),'a') as f:
            print(time.strftime('%F %T'),message,file=f)
    except OSError: pass

def stop_session(proc, first, grace):
    """Only signal descendants in the private session created by Popen."""
    if proc is None:
        return True
    sid=proc.pid
    def remaining():
        proc.poll()
        found=[]
        for p in Path('/proc').glob('[0-9]*/stat'):
            try:
                fields=p.read_text().rsplit(')',1)[1].split()
                if fields[0]!='Z' and int(fields[3])==sid and p.stat().st_uid==os.getuid():
                    found.append(int(p.parent.name))
            except (FileNotFoundError,ProcessLookupError,PermissionError):
                pass
        return found
    if proc.poll() is None and first:
        proc.send_signal(first)
    try:proc.wait(timeout=grace)
    except sp.TimeoutExpired:pass
    for sig,timeout in ((signal.SIGTERM,3.),(signal.SIGKILL,1.)):
        live=remaining()
        if not live:return True
        for pid in live:
            try:
                if os.getsid(pid)==sid:os.kill(pid,sig)
            except ProcessLookupError:pass
        end=time.monotonic()+timeout
        while time.monotonic()<end and remaining():
            time.sleep(.1)
    return not remaining()

def say(message):
    print(message, flush=True)

def main(entry):
    if not sys.stdin.isatty():
        say('请在交互终端运行 ~/tele18。')
        return 2
    with entry.open('rb') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            say('已有 tele18 窗口，请回到原窗口。')
            return 1
        if sp.run(['pgrep', '-x', 'dexbot2_real'], stdout=sp.DEVNULL).returncode != 1:
            say('无法确认遥控进程空闲，未启动。')
            return 1
        import tempfile
        with tempfile.TemporaryDirectory(prefix='v18-') as folder:
            os.environ['V18_OPERATOR']=os.path.join(folder,'operator')
            os.environ['V18_ROOT']=str(entry.parent)
            return supervise(entry)

def request_base(message):
    import socket
    try:
        with socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM) as sock:
            sock.setblocking(False)
            sock.sendto(message,
                        os.environ['V18_OPERATOR'])
    except OSError as exc:
        say('未能提交底盘请求，请核对 V18 状态 '+str(exc))

def supervise(entry):
    exiting = False
    def stop(sig, frame):
        nonlocal exiting
        exiting = True
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, stop)
    import threading
    closing = threading.Event()
    def spawn(action):
        proc = sp.Popen(['bash',str(entry),action], start_new_session=True,
                        stdin=sp.DEVNULL, stdout=sp.PIPE, stderr=sp.STDOUT)
        proc.reader=threading.Thread(target=relay_output,args=(proc.stdout,action,closing),daemon=True)
        proc.reader.start()
        return proc
    def read(wait):
        if not select.select([sys.stdin], [], [], wait)[0]:
            return None
        # Canonical tty reads one line. Leave any other Enter in the tty
        # so tcflush can discard it before offering the next takeover.
        line = os.read(sys.stdin.fileno(),4096).decode(errors='replace')
        return line.strip().lower() if line else 'q'
    def owned():
        path = entry.parent / 'install/dexbot2_hardware/lib/dexbot2_hardware/dexbot2_real'
        rows = sp.run(['ps','-C','dexbot2_real','-o','pid=,args='],
                      text=True, stdout=sp.PIPE).stdout.strip().splitlines()
        if len(rows) != 1 or str(path) not in rows[0].split():
            return False
        pid = int(rows[0].split()[0])
        try:
            while pid > 1:
                if pid == server.pid:
                    return True
                pid = int(Path(f'/proc/{pid}/stat').read_text().rsplit(')',1)[1].split()[1])
        except (OSError, ValueError, IndexError):
            return False
        return False
    say('1/3  连接中 · PICO 打开 https://192.168.1.114:8012/')
    server = spawn('启动')
    pending = None
    needs_release = False
    try:
        notified = False
        remind = time.monotonic()+60
        while not exiting and server.poll() is None and not owned():
            if not notified and time.monotonic() >= remind:
                say('启动进程仍在运行，尚未确认唯一的 V18 控制进程。继续等待，输入 q 回车退出。')
                notified = True
            if read(.25) == 'q':
                return 0
        if exiting: return 0
        if server.poll() is not None:
            say(f'遥控启动失败，启动进程退出码 {server.returncode}，请检查上方日志。')
            return 1
        # Wait for observation only. Ignore any early Enter. The operator
        # must confirm after readiness, including after an unsuccessful attempt.
        def wait_ready():
            nonlocal pending
            pending = spawn('等待就绪')
            while pending.poll() is None and not exiting and server.poll() is None:
                if read(.2) == 'q':
                    return False
            if exiting or server.poll() is not None or pending.poll() != 0:
                return False
            termios.tcflush(sys.stdin, termios.TCIFLUSH)
            return True
        if not wait_ready():
            return 1 if pending.returncode else 0
        prompt='2/3  已就绪 · 松开握把和扳机，摇杆回中，回车接管。'
        say(prompt)
        while not exiting and server.poll() is None:
            if needs_release and pending is not None and pending.poll() is not None:
                if pending.returncode==11:
                    needs_release=False
                    say('【已释放】等待输入恢复，重新接管前请将摇杆回中。')
                    if not wait_ready():
                        return 1 if pending.returncode else 0
                    say(prompt)
                else:
                    pending=None
                    say('未确认释放。r 回车重新检查状态，q 回车退出。')
                continue
            line=read(.25)
            if line is None: continue
            if line=='q': return 0
            if needs_release:
                if line=='r' and pending is None and owned():
                    pending=spawn('等待释放')
                elif line=='base' and owned():
                    request_base(f'base {time.monotonic_ns()}'.encode())
                else:say('底盘随整机接管，B 总停，q 退出。仅在提示后输入 base 恢复底盘。')
                continue
            if line!='':
                say(prompt)
                continue
            if not owned():
                say('未确认唯一的本窗口 V18 进程，取消接管。')
                return 1
            pending=spawn('接管')
            needs_release=True
            while pending.poll() is None and not exiting and server.poll() is None:
                if read(.2)=='q': return 0
            if exiting: return 0
            if pending.poll()==11:
                # Explicit rejection followed by the complete release check.
                continue
            if pending.returncode==10:
                needs_release=False
                say('尚未接管。请核对上面的原因，等待重新就绪。')
                if not wait_ready():
                    return 1 if pending.returncode else 0
                say(prompt)
            elif pending.returncode==0:
                pending=spawn('等待释放')
                say('3/3  控制中 · 底盘随整机接管，左摇杆驾驶 · B 总停 · q 退出。断流可能卸力。')
            else:
                say('未确认接管成功，正在请求释放。')
                return 1
        if not exiting:
            say(f'启动进程意外退出，退出码 {server.returncode}，请核对 S600 的 RT 状态。')
            return 1
        return 0
    finally:
        request_base(b'shutdown')
        release='无需释放'
        try:
            if pending is not None:
                stop_session(pending,signal.SIGTERM,2)
            if needs_release:
                release='未确认释放，请检查 S600 写入状态'
                say('正在请求释放，请等待 S600 关闭写入的回执。')
                if owned():
                    helper=spawn('窗口释放')
                    try:
                        if helper.wait(timeout=45)==0:
                            release='已确认释放'
                    except sp.TimeoutExpired:
                        stop_session(helper,signal.SIGTERM,2)
                say(release)
        finally:
            closing.set()
            ros_ok=stop_session(server,signal.SIGINT,12)
            for proc in (server,pending):
                if proc is not None:
                    proc.reader.join(timeout=.3)
            record('orin',f'{release}，V18 会话退出={ros_ok}，停车状态以驱动反馈为准')
        if release.startswith('未确认') or not ros_ok:
            return 1

if __name__=='__main__':
    sys.exit(window('orin',lambda:main(Path(sys.argv[1]).resolve())))
