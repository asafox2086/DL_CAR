from pathlib import Path
import json,hashlib,zipfile,sys,io,os,shutil
d=Path('output/第3组_直接接手_20261215')
e=d/'小车实验证据/109_20261215'
import getpass,secrets,re
sys.path.insert(0,'tmp/handoff_zip_deps')
import pyzipper
cred=getpass.getpass('Group credential (hidden): ')
if len(cred)!=24 or not cred.isascii() or any(c.isspace() for c in cred):raise SystemExit('format')
readme=d/'00_接手先读.md'
text=readme.read_text(encoding='utf8').replace('获授权组员用 7-Zip 和单独提供的解锁码打开 [课堂口令加密包](组内授权/Atlas_AES256.zip)，只在终端提示处输入。解锁码与口令请勿粘贴到 AI 对话。','获授权组员见 [组内登录信息](组内授权/登录信息.txt)，只在终端提示处输入密码。向 AI 提供材料时排除“组内授权”目录。')
readme.write_text(text,encoding='utf8')
for x in re.findall(r'\]\(([^)]+)\)',text):
 if not x.startswith(('组内授权/','http')):assert (d/x).exists(),x
access=("第 3 组 · 仅限授权成员，请勿上传本文件到聊天或公开仓库。\r\n"
"小车 SSH　ubuntu@192.168.1.109:22\r\n手册出厂默认密码　turtlebot4（如已变更请以实验室交付密码为准）\r\n"
"HP 本机生成私钥　%USERPROFILE%\\.ssh\\id_ed25519_tb4_start\r\n"
"Atlas　lab_c1g03@10.254.30.107　推理隧道端口 2222\r\n"
"课堂口令　"+cred+"\r\n"
"Atlas 主机　atlas200i-afe7ca\r\n"
"Atlas 主机指纹　SHA256:kmt4/buw4JnH1ptd2boN/pdjf2026I0C5sVGjf/mUHc\r\n").encode('utf-8-sig')
entry='组内授权/登录信息.txt'
files={}
for p in d.rglob('*'):
 if p.is_file():
  name=p.relative_to(d).as_posix()
  if name.startswith('车端核对/') or name=='SHA256SUMS.txt' or '__pycache__' in name:continue
  assert not name.endswith(('.pem','.key','.token','/id_ed25519_tb4_start'))
  files[name]=p
key=secrets.token_hex(10)
dest=d.parent/'第3组_小车实验完整交接_20261215.zip'
assert not dest.exists()
prefix='Group3/'
def data(n):return access if n==entry else files[n].read_bytes()
def digest(b):return hashlib.sha256(b).hexdigest()
hashes={}
with pyzipper.AESZipFile(dest,'x',compression=pyzipper.ZIP_DEFLATED,encryption=pyzipper.WZ_AES) as z:
 z.setpassword(key.encode());z.setencryption(pyzipper.WZ_AES,nbits=256)
 for n in sorted(list(files)+[entry]):
  b=data(n)
  if n!=entry:assert cred.encode() not in b
  hashes[n]=digest(b)
  z.writestr(prefix+n,b,compress_type=pyzipper.ZIP_STORED if n.endswith(('.png','.jpg','.mp4','.zip','.docx','.npz')) else pyzipper.ZIP_DEFLATED)
 z.writestr(prefix+'SHA256SUMS.txt',''.join(v+'  '+k+'\n' for k,v in hashes.items()).encode('utf8'))
with pyzipper.AESZipFile(dest) as z:
 z.setpassword(key.encode())
 assert len(z.namelist())==len(hashes)+1
 assert all(i.flag_bits&1 and i.wz_aes_strength==3 for i in z.infolist())
 assert z.testzip() is None
 for n,v in hashes.items():assert digest(z.read(prefix+n))==v
 assert z.read(prefix+entry)==access
 print('count',len(z.namelist()),'bytes',dest.stat().st_size,'unlock',key)

