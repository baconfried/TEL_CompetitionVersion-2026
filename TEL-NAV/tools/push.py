"""把 src/ 傳到 Pi 的 ~/ros2_ws/src/（VS Code「Pi：傳程式」「Pi：傳程式＋編譯」「Pi：部署」用；第 6 部分 11/12）。

為什麼不用 scp：筆電傳資料給這片 Pi 時，筆電的 USB 網卡偶爾會逾時重設、網路線斷 2 s（HANDOFF「待確認」筆電 ↔ 這片 Pi
那一項），scp 傳到一半就失敗。這裡把 src/ 打包（tar.gz，不含 __pycache__），切成小塊，一塊一個 ssh、失敗等一下重傳，
最後在 Pi 上比對 SHA-256；第 5 部分用過的做法（共用筆記資料夾的 push.py）正式放進專案。

另外跟 scp 不一樣的地方：Pi 上每個套件的資料夾整個換掉，所以筆電上刪掉、改名的檔案 Pi 上也會不見（scp 不會刪）。
上一版搬到 Pi 的 ~/tel-nav-src-prev/（不能放在 ~/ros2_ws 裡：colcon 會找到兩份同名的套件）。~/ros2_ws/src/ 裡不是
這個 src/ 的東西（install.sh 下載的 sllidar_ros2）不動。

  python tools/push.py [--target ros2@10.69.98.11] [--chunk 位元組] [--build] [--restart]
    --build     傳完編譯（colcon build --symlink-install，Release）
    --restart   最後重新啟動 tel-nav.service，印它的狀態
在 TEL-NAV 資料夾執行（VS Code 的 task 會設好）。只用筆電的 ssh（金鑰登入），不用裝別的。
"""

import argparse
import hashlib
import io
import os
import subprocess
import sys
import tarfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, '..', 'src')
STAGE = '.tel-push'  # Pi 上暫放的資料夾（家目錄底下）
PREV = 'tel-nav-src-prev'
SKIP_DIRS = {'__pycache__', '.pytest_cache'}
SKIP_SUFFIX = ('.pyc', '.pyo')


def pack(src):
    """src/ → tar.gz 的 bytes（相對路徑：tel_nav_bringup/...、README.md）。回傳 (資料, 檔案數)。"""
    buf = io.BytesIO()
    n = 0
    with tarfile.open(fileobj=buf, mode='w:gz') as tar:
        for root, dirs, files in os.walk(src):
            dirs[:] = sorted(d for d in dirs if d not in SKIP_DIRS)
            for f in sorted(files):
                if f.endswith(SKIP_SUFFIX):
                    continue
                path = os.path.join(root, f)
                info = tar.gettarinfo(path, arcname=os.path.relpath(path, src).replace(os.sep, '/'))
                info.mode = 0o755 if f.endswith('.sh') else 0o644
                info.uid = info.gid = 0
                info.uname = info.gname = ''
                with open(path, 'rb') as fh:
                    tar.addfile(info, fh)
                n += 1
    return buf.getvalue(), n


def chunks(data, size):
    return [data[i:i + size] for i in range(0, len(data), size)]


def install_script(stage=STAGE, prev=PREV):
    """Pi 上：解開、每個套件的資料夾整個換掉（舊的搬到 ~/prev/），src/ 最上層的檔案（README.md）覆蓋。"""
    return f'''set -e
cd ~/{stage}
rm -rf x && mkdir x && tar -xzf src.tgz -C x
count=$(find x -type f | wc -l)
mkdir -p ~/ros2_ws/src ~/{prev}
for p in x/* ; do
  n=$(basename "$p")
  if [ -d "$p" ]; then
    rm -rf ~/{prev}/"$n"
    if [ -e ~/ros2_ws/src/"$n" ]; then mv ~/ros2_ws/src/"$n" ~/{prev}/"$n"; fi
    mv "$p" ~/ros2_ws/src/"$n"
  else
    cp "$p" ~/ros2_ws/src/"$n"
  fi
done
echo "換好了：$count 個檔（套件：$(cd ~/ros2_ws/src && ls -d tel_* | tr '\\n' ' ')）；上一版在 ~/{prev}/"
cd ~ && rm -rf ~/{stage}
'''


class Pi:
    def __init__(self, target, timeout=40):
        self.target = target
        self.timeout = timeout

    def run(self, cmd, data=b'', stream=False):
        args = ['ssh', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=10', '-o', 'ServerAliveInterval=5', self.target, cmd]
        if stream:  # 輸出直接印出來（編譯、重開服務）
            return subprocess.run(args, input=data).returncode, ''
        try:
            p = subprocess.run(args, input=data, capture_output=True, timeout=self.timeout)
        except subprocess.TimeoutExpired:
            return -1, ''
        return p.returncode, p.stdout.decode('utf-8', 'replace')

    def retry(self, cmd, data=b'', tries=8, wait=6.0, check=None):
        """失敗（ssh 斷了、回傳碼不是 0、check 不過）就等 wait 秒重來（網路線斷約 2 s 才恢復）。回傳 (成功, 輸出, 重試次數)。"""
        for k in range(tries):
            rc, out = self.run(cmd, data)
            if rc == 0 and (check is None or check(out)):
                return True, out, k
            time.sleep(wait)
        return False, out, tries


def main(argv=None):
    p = argparse.ArgumentParser(description='把 src/ 分塊傳到 Pi 的 ~/ros2_ws/src/（網路線會斷也傳得過去）')
    p.add_argument('--target', default='ros2@10.69.98.11', help='Pi 的帳號和位址（VS Code 的 tel.piTarget）')
    p.add_argument('--chunk', type=int, default=32 * 1024, help='每塊幾個位元組（預設 32 KB；一直斷的話改小，例如 4096）')
    p.add_argument('--build', action='store_true', help='傳完編譯（colcon build --symlink-install，Release）')
    p.add_argument('--restart', action='store_true', help='最後重新啟動 tel-nav.service')
    args = p.parse_args(argv)
    sys.stdout.reconfigure(errors='replace', line_buffering=True)
    pi = Pi(args.target)
    t0 = time.monotonic()

    data, n = pack(SRC)
    digest = hashlib.sha256(data).hexdigest()
    parts = chunks(data, args.chunk)
    print(f'src/ 打包好了：{n} 個檔、{len(data) / 1024:.0f} KB，分成 {len(parts)} 塊傳到 {args.target}')
    ok, _, _ = pi.retry(f'rm -rf ~/{STAGE} && mkdir -p ~/{STAGE} && echo ok', check=lambda o: 'ok' in o, tries=4)
    if not ok:
        print(f'連不到 {args.target}：USB 網卡插著嗎？筆電要有 10.69.98.x/24 的位址（這台是「乙太網路 6」的 10.69.98.5）')
        return 2
    retries = 0
    for k, part in enumerate(parts):
        name = f'~/{STAGE}/p{k:05d}'
        ok, _, again = pi.retry(f'cat > {name} && stat -c %s {name}', part,
                                check=lambda o, size=len(part): o.strip().splitlines()[-1:] == [str(size)])
        retries += again
        if not ok:
            print(f'第 {k + 1}／{len(parts)} 塊重傳 8 次都傳不過去：網路線一直斷？--chunk 改小再試（Pi 上還是舊的程式）')
            return 1
    ok, out, again = pi.retry(f"cd ~/{STAGE} && cat p* > src.tgz && sha256sum src.tgz | cut -d' ' -f1",
                              check=lambda o: len(o.strip()) == 64)
    retries += again
    if not ok or out.strip() != digest:
        print(f'SHA-256 不一樣（Pi 上 {out.strip()[:16]}…，筆電 {digest[:16]}…）：傳壞了，再跑一次（Pi 上還是舊的程式）')
        return 1
    ok, out, again = pi.retry('bash -s', install_script().encode(), tries=4, check=lambda o: '換好了' in o)
    if not ok:
        print('Pi 上解開、換資料夾失敗：' + out.strip())
        return 1
    print(f'傳好了（{time.monotonic() - t0:.0f} s，重傳 {retries} 次，SHA-256 一樣）；{out.strip().splitlines()[-1]}')

    if args.build:
        print('---- 編譯（colcon build --symlink-install，Release）')
        rc, _ = pi.run('cd ~/ros2_ws && source /opt/ros/jazzy/setup.bash && '
                       'colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release', stream=True)
        if rc != 0:
            print(f'編譯失敗（結束碼 {rc}）')
            return 1
    if args.restart:
        print('---- 重新啟動 tel-nav.service')
        rc, _ = pi.run('sudo systemctl restart tel-nav.service && sleep 3 && systemctl is-active tel-nav.service && '
                       'journalctl -u tel-nav.service -n 15 --no-pager -o cat', stream=True)
        if rc != 0:
            print('服務沒有起來：「Pi：看 log」')
            return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
