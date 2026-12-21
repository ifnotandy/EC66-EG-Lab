"""测试用假 ssh：替代 OpenSSH 客户端，把「上传 zip + 运行 bridge_main」在本机模拟执行。

只被 tests/test_remote.py 使用。需要环境变量 FAKE_REMOTE_ROOT 指向临时目录；
FAKE_SSH_FAIL=host1,host2 可让指定 host 模拟连接被拒（exit 255）。
"""
import os
import sys
import zipfile
from pathlib import Path

args = sys.argv[1:]
command = args[-1]
host = args[-2]
root = Path(os.environ["FAKE_REMOTE_ROOT"])
fail = {h.strip() for h in os.environ.get("FAKE_SSH_FAIL", "").split(",") if h.strip()}

if host in fail:
    sys.stderr.write(f"ssh: connect to host {host} port 22: Connection refused\n")
    sys.exit(255)

if command.startswith("cat > "):
    zip_path = root / "skydive_bridge.zip"
    zip_path.parent.mkdir(parents=True, exist_ok=True)
    data = sys.stdin.buffer.read()
    zip_path.write_bytes(data)
    with zipfile.ZipFile(zip_path) as z:      # 校验上传的是完整 zip
        z.namelist()
    sys.exit(0)

if "bridge_main.py" not in command:
    sys.stderr.write("fake ssh: unexpected remote command\n")
    sys.exit(2)

extract = root / "skydive_bridge"
with zipfile.ZipFile(root / "skydive_bridge.zip") as z:
    z.extractall(extract)
p = str(extract / "bridge_main.py").replace("\\", "/")
# Windows os.execv 直接拼命令行：代码不能含空格，且只用单引号
code = ("p=%r;exec(compile(open(p,'rb').read(),p,'exec'),"
        "{'__file__':p,'__name__':'__main__'})" % p)
os.execv(sys.executable, [sys.executable, "-B", "-c", code])
