from pathlib import Path
from docx import Document
from docx.shared import Pt, Inches,RGBColor
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.enum.table import WD_TABLE_ALIGNMENT,WD_CELL_VERTICAL_ALIGNMENT
from docx.enum.text import WD_ALIGN_PARAGRAPH
from PIL import Image
import json
b=Path('小车实验证据/109_20261212')
j=b/'joint_check_01'
out=Path('output/第3组_机器人实践报告_实测版.docx')
d=Document()
sect=d.sections[0]
sect.page_width=Inches(8.5);sect.page_height=Inches(11)
sect.left_margin=sect.right_margin=sect.top_margin=sect.bottom_margin=Inches(1)
sect.header_distance=sect.footer_distance=Inches(.51)
def add(x,name,**kw):
 e=OxmlElement('w:'+name)
 for k,v in kw.items():e.set(qn('w:'+k),str(v))
 x.append(e)
 return e
teal='006D68';navy='173A52';slate='43586B';dim='546879'
def font(r,z=12,c='1F3040',bh=False):
 r.font.name='Times New Roman'
 r.font.size=Pt(z);r.font.bold=bh;r.font.color.rgb=RGBColor.from_string(c)
 f=r._element.get_or_add_rPr().rFonts
 f.set(qn('w:eastAsia'),'Microsoft YaHei')
 for key in list(f.attrib):
  if 'theme' in key.lower():del f.attrib[key]
def style(p,ln,pre=0,post=0):
 x=p.paragraph_format
 x.space_before=Pt(pre);x.space_after=Pt(post);x.line_spacing=Pt(ln)
 x.widow_control=False
 add(p._p.get_or_add_pPr(),'snapToGrid',val=0)
for s,z in [('Normal',12),('Heading 1',16),('Heading 2',13),('Title',19),('Caption',10),('Footer',9),('Header',9)]:
 a=d.styles[s]
 font(a,z,'000000',s in ('Heading 1','Heading 2','Title'))
 for e in a.element.xpath('./w:pPr/w:pBdr'):e.getparent().remove(e)
def txt(p,t,z=12,c='1F3040',bold=False):
 r=p.add_run(t);font(r,z,c,bold);return r
def para(t,z=12,col='1F3040',ln=18,pre=0,post=5,bold=False,sty='Normal'):
 p=d.add_paragraph(style=sty);style(p,ln,pre,post)
 txt(p,t,z,col,bold)
 return p
def page(k,h,n=0):
 k1=para(k,10,teal,16,0,4,True)
 if n:k1.paragraph_format.page_break_before=True
 para(h,17 if n else 19,'101B27',30,0,10,True,'Heading 1' if n else 'Title')
def sub(h):para(h,13,navy,21,6,4,True,'Heading 2')
def cap(t):para(t,10,dim,15,4,3)
def tab(data,width=None,sz=10.5,rh=24,align=(),header=True):
 t=d.add_table(rows=0, cols=len(data[0]))
 t.autofit=False;t.alignment=WD_TABLE_ALIGNMENT.CENTER
 width=width or [6.5/len(data[0])]*len(data[0])
 for i,w in enumerate(width):t.columns[i].width=Inches(w)
 pr=t._tbl.tblPr
 borders=add(pr,'tblBorders')
 for k in ['top','bottom','left','right','insideH','insideV']:add(borders,k,val='single',sz=4,color='D8E1E8')
 margin=add(pr,'tblCellMar')
 for k,v in [('top',46),('bottom',46),('left',103),('right',103)]:add(margin,k,w=v,type='dxa')
 for i,row in enumerate(data):
  a=t.add_row();a.height=Pt(rh-4)
  add(a._tr.get_or_add_trPr(),'cantSplit')
  if header and i==0:add(a._tr.get_or_add_trPr(),'tblHeader')
  for k,s in enumerate(row):
   cel=a.cells[k];cel.width=Inches(width[k]);cel.vertical_alignment=WD_CELL_VERTICAL_ALIGNMENT.CENTER
   hd=(header and i==0)
   add(cel._tc.get_or_add_tcPr(),'shd',fill=navy if hd else ('EFF5F7' if i%2==0 else 'FFFFFF'))
   p=cel.paragraphs[0];style(p,sz+5)
   p.alignment=2 if k in align else (0 if header else 1)
   if hd:p.paragraph_format.keep_with_next=True
   txt(p,s,sz,'FFFFFF' if hd else (teal if k==0 or not header else '193243'),hd or k==0 or not header)
 return t
def imgrow(files,width,label):
 p=d.add_paragraph();p.alignment=1
 p.paragraph_format.keep_with_next=True;p.paragraph_format.space_before=Pt(3);p.paragraph_format.space_after=Pt(0);p.paragraph_format.line_spacing=1
 for i,f in enumerate(files):
  if i:txt(p,'   ',8)
  p.add_run().add_picture(str(f),width=Inches(width))
 cap(label)
def hf(p,t,end):
 style(p,15)
 txt(p,t,9,slate,True)
 add(p.add_run()._r,'ptab',alignment='right',relativeTo='margin',leader='none')
 txt(p,end,9,teal,True)
hf(sect.header.paragraphs[0],'深度学习与强化学习     机器人实践','第 3 组     2026 年 12 月 12 日')
ft=sect.footer.paragraphs[0];hf(ft,'TurtleBot 4     192.168.1.109','实机复现记录      ')
add(ft._p,'fldSimple',instr='PAGE')
page('01    项目目标与分工','校园垃圾捡拾机器人案例复现')
para('本组以校园空瓶捡拾为场景，在 TurtleBot 4 上测试底盘、机械臂和端侧视觉的协作。地面实验记录了四段运动与地图更新，桌面实验测得空瓶三维坐标，并用激光雷达复核了瓶身位置。')
sub('设备与连接方式')
tab([['设备','本组实测配置'],['小车主机','192.168.1.109，ROS 2 Humble，通信域 96。无线网卡地址为 e4:5f:01:cf:19:d6。'],['车载设备','OAK-D 相机、激光雷达、Create 3 底盘、独立供电的五舵机机械臂。转接板序列号为 AL02B9AW。'],['推理板','Atlas 10.254.30.107，小车直连，AscendCL 运行 YOLOv5s-COCO。']],[1.24,5.26])
sub('六项复现关口')
tab([['编号','关口','实测环节','观察结果'],['E01','连接与自检','SSH 登录与自检','车载服务处于运行状态，设备标识与本组登记一致。'],['E02','底盘与感知','键控与传感器采样','三段直行合计 13.78 cm，左转 13.34°。'],['E03','机械臂','五轴标定与点动','标定回程误差最大 2 刻度，手腕和夹爪往返误差分别为 1 和 0 刻度。'],['E04','建图与地图','SLAM 建图与保存','直行前后，空闲栅格从 11,981 个增至 14,404 个。'],['E05','识别与定位','目标检测与测距','首轮 14 帧均检出空瓶，13 帧配对深度，三帧定位偏差为 6.3 mm。'],['E06','联合验证','停车复核、联合预检','白标高瓶两次通过雷达复核。联合预检停在抓取路径文件读取环节。']],[.58,1.09,1.56,3.27],10.2,26)
sub('分工记录')
para('按底盘与地图、端侧推理、机械臂和联调区分工作内容。成员姓名、负责模块、操作记录及评分由各人据实填写在末页。')
cap('依据《深度学习与强化学习 机器人实践结课任务书（修订）》第四、七节。编号对应末页附件索引。')
page('02    新知识学习      03    系统架构与原理','从相机图像到瓶身位置',1)
sub('图 1    信息流与控制关系')
tab([['OAK-D 彩色帧','→','车端压缩 JPEG','→','Atlas 目标检测'],['相机内参与深度','→','按时间戳配对','←','检测框与置信度'],['相机到底盘的 TF','→','瓶身三维坐标','→','停车时复核目标'],['激光雷达与里程计','→','SLAM 栅格地图','→','检查起点净空'],['关节点动目标','→','机械臂执行','→','位置与电流反馈']],[1.93,.36,1.85,.36,2],10.5,31,header=False)
cap('相机和雷达分别测量目标。程序把观测值换算到底盘坐标系，比较两种传感器报告的瓶身位置。')
sub('ROS 2 如何把图像送到推理板')
para('相机节点发布 /oakd/rgb/preview/image_raw。车端 atlas_bridge.py 订阅该话题，通过小车到 Atlas 的 SSH 连接发送图像。返回结果保留源图时间戳，车端再向 /atlas/yolo/detections 发布目标类别、检测框、置信度和耗时。')
sub('从二维像素恢复三维位置')
para('bottle_localize.py 将瓶身采样点映射到深度图，剔除空值和背景。若校正后的归一化像素为 (u, v)，深度为 Z，则相机坐标为 (uZ, vZ, Z)。')
para('TF 给出相机与底盘之间的坐标变换。将点换算到 base_link 后，X 轴向前、Y 轴向左、Z 轴向上。连续三帧取各轴中位数，用各帧到中位点的最大距离衡量波动。')
sub('动作如何接收反馈')
para('SLAM 结合 /scan 与 /odom 更新地图和位姿。地面键控时，我们从里程计读出直行距离与转角，并在停车后核对速度。机械臂点动时，程序逐次读取位置与电流，比较目标刻度和实际刻度，记录回位误差。')
cap('对应程序为 robot/atlas_bridge.py、bottle_localize.py、mission_plan.py 与 bottle_pick.py。')

page('04    案例复现与结果      E01、E02、E04','底盘运动与局部建图',1)
sub('核对设备与传感器')
para('通过 SSH 登录小车，核对 identity.json 中的无线网卡地址与通信域，再运行 doctor。车载服务处于 active 状态。10 秒内收到 98 条雷达消息、260 条里程计消息和 100 帧彩色图像。静止时速度为零，消息仍在更新。')
sub('地面键控实验')
para('先用 keyboard-check 检查离座、车轮及危险事件。以每段首末里程计的平面距离记录位移，用航向差记录转角。下表列出地面实测的四段动作。')
tab([['按键与动作','位移 / cm','转角 / °','停止原因'],['W 直行 1','3.90','+0.39','危险状态消息更新中断'],['W 直行 2','6.28','−0.22','危险状态消息更新中断'],['A 左转','0.21','+13.34','空格停车，Q 退出'],['W 直行 3','3.60','+0.47','空格停车，Q 退出']],[1.45,1.09,1,2.96],10.5,25,(1,2))
cap('四段结束时线速度和角速度均为零。保护停车后重新检查再继续。视频对应 movement_1212.mp4。')
sub('同一 SLAM 会话中的两幅地图')
maps=[]
for id in ['102231','102501']:
 f=Path('tmp/report_refresh')/(id+'.png')
 Image.open(b/('20261212_'+id)/'map.pgm').save(f)
 maps.append(f)
imgrow(maps,3.14,'图 2    左图为首次直行前的 302 × 172 栅格图。右图为前两次直行后的 303 × 176 栅格图。')
para('用 save-map 保存 PGM 灰度图和 YAML 参数。每格边长 5 cm，黑色为占用，白色为空闲，灰色为未知。前两段共前进约 10.18 cm，空闲格从 11,981 增至 14,404。')
page('04    案例复现与结果      E03','机械臂初始位与空载点动',1)
para('ArmCheck 从 FTDI 转接板读取 11 至 15 号舵机的实时位置、通电状态、电流及温度。桌面实验中底盘保持静止，现场确认支撑独立承重、空爪净空后，程序以实测位置为目标建立保持力。')
sub('五轴初始位和标定回程值')
tab([['项目','11 底座','12 肩部','13 肘部','14 手腕','15 夹爪'],['登记初始位','3266','2322','1907','2936','−211'],['首次标定回程值','3265','2320','1906','2936','−211'],['上力前读数','2982','2063','2298','2644','4049'],['点动后复查','2981','2064','2297','2646','4050']],[1.45,1.01,1.01,1.01,1.01,1.01],10.2,25,(1,2,3,4,5))
cap('表 1    单位为编码器刻度。夹爪使用多圈计数。表中回程误差按同一上电周期的起点和终点计算。')
para('本车配置与本地存档的 SHA-256 一致。首次标定时，五轴分别双向短步后返回，与登记初始位最多相差 2 刻度。16:03 执行 ArmHome 时，当前姿态超出登记范围，程序转入碰撞模型检查，在规划阶段返回 blocked（退出码 2）。')
sub('手腕与夹爪往返测试')
tab([['关节','起点','最远点','回程稳定值','回位误差','最低电压'],['15 号夹爪','4050','4070','4050','0','12.2 V'],['14 号手腕','2645','2655','2646','1','12.3 V']],[1.19,.8,.94,1.26,1.14,1.17],10.4,26,(1,2,3,4,5))
cap('表 2    两次合计 113 组采样。最远点取采样最大值，回位误差为稳定读数与起点之差的绝对值。')
para('上力后 60 组采样的最低电压为 12.3 V。点动时其他轴最多偏移 1 刻度。末次复查五轴错误码均为零。')
sub('底座点动的跟随误差')
para('11 号底座两次正向点动的目标分别为 3054 和 1611，实测为 3047 和 1605。两次误差分别为 7 和 6 刻度，均超过 4 刻度判据。反向复测停在底盘静止检查环节。')
cap('依据 arm_config.json、E03-home-audit.json、E03-桌面点动.csv 与 J/E03-ArmHome-1603.txt。')
page('04    案例复现与结果      E05','实时识别与瓶身三维定位',1)
para('小车固定在桌面，使用 Atlas 直连推理。第 1 轮的 14 帧均检出瓶子，置信度中位数为 85.2%。推理耗时中位数为 23.2 ms，请求往返为 187.2 ms，帧龄为 394.7 ms。帧龄还包含采集到发送之间的等待。')
trials=[]
for folder in sorted(j.glob('E05_table_run*')):
 if not (folder/'result.json').exists(): continue
 data=json.loads((folder/'result.json').read_bytes())
 if data.get('confirmed'):trials.append((folder,data))
files=[fl/(str(t['confirmed']['stamp_ns'])+'.jpg') for fl,t in trials[:2]]
imgrow(files,3.13,'图 3    前两轮车载相机原始帧。第 1 轮定位确认帧检测框左上角为 (254, 261)，右下角为 (335, 474)。')
s=[['轮次','检出 / 总帧','配对帧','前向 X','左向 Y','高度 Z','最大偏差']]
for fl,t in trials[:2]:
 m=t['confirmed']
 s.append([fl.name[-1],str(t['bottle'])+' / '+str(t['frames']),str(t['paired'])]+[f"{m[a]*100:.2f}" for a in 'xyz']+[f"{m['spread_mm']:.1f} mm"])
tab(s,[.62,1.1,.81,.89,.89,.91,1.28],10.0,25,(1,2,3,4,5,6))
cap('表 3    XYZ 单位为厘米，左向为正。最大偏差取连续三帧相对中位点的最大距离。')
sub('近距深度核验')
para('第 1 轮有 13 帧与深度图完成配对并形成点簇。瓶身每帧采样 247 个位置，有效点中位数为 229。定位确认帧聚类保留 169 个点，彩色与深度帧时间差为 0.1 ms。三帧确认点在车前 35.29 cm、左侧 2.80 cm、高 10.17 cm。')
para('联合示教要求前向 27.5 至 32.5 cm，横向绝对值不超过 7.5 cm。前两轮前向分别比上限多 2.79 和 0.69 cm。坐标取自相机可见的瓶身表面。')
para('第 3 轮换用白标高瓶。独立采样中 42 帧均检出瓶子，28 帧完成深度配对。程序记录三帧确认字段为 null。同一位置另做两次停车复核，见下页。')
cap('配套视频 bottle_live.mp4 长约 11.6 秒。对应的 45 个推理源帧均检测到瓶子。')

page('04    案例复现与结果      E06      05    问题诊断与分析','停车定位与联合预检',1)
sub('联合预检的停止位置')
para('MissionCheck 读取实时地图，确认底盘离座并停稳。程序随后读取本车抓取示教文件 bottle_pick_profile.json，操作系统返回文件查找错误（Errno 2），联合预检在此停止。')
para('另一次实时地图检查中，以车体为中心、半径 0.26 m 的范围内共有 89 个栅格。首批 6 帧每帧有 11 个未知格，第二批 3 帧每帧有 9 个。两批的占用格数均为零。程序要求起点周围全部栅格为空闲，因此 9 帧均返回 safe=false。')
sub('关键问题与复测依据')
tab([['现象','定位与处理','实测结果'],['透明瓶有框，深度点不足','统计配对帧中瓶身采样点的有效数量。现场调整瓶身朝向，再取相同数量的采样位置。','有效点中位数由 13 升至 235。两批样本分别为 40 帧和 5 帧，遮挡也有变化。'],['彩色与深度图不同步','自检原先在各通道取得两帧便选帧。改为在原有 12 秒内等候新鲜配对，保留 60 ms 判据。','首次读到 699.84 ms。修改后在座和离座各复测一次，帧差均为 0.07 ms。'],['空载点动触发低压保护','13 号读到 10.7 V，低于 10.8 V 保护值。检查独立供电，在稳固支撑下重新采样。','手腕往返时最低 12.3 V，夹爪往返时最低 12.2 V。两次动作均回到起点附近。']],[1.35,2.64,2.51],10.4,28)
sub('停车定位复核')
para('第 2 轮有 5 帧雷达扫描各命中 3 点，角度覆盖低于程序要求的 4 个区间，复核中断。第 3 轮换用白标高瓶并调整位置，两次雷达检查均通过。')
tab([['复核','前向 / cm','左向 / cm','高度 / cm','三帧偏差','示教窗口'],['第 3 轮','32.79','0.41','12.35','4.0 mm','超出'],['原位复测','32.39','0.12','12.42','2.5 mm','进入']],[1.06,1.08,1.08,1.08,1.12,1.08],10,24,(1,2,3,4))
cap('复测时 3 帧雷达各命中 6、4、5 点，共覆盖 4 个角度区间。两次前向读数相差 4 mm，分别落在 32.5 cm 上限的两侧。')
page('06    总结      07    个人贡献与自评','实测总结与证据索引',1)
para('本组用里程计核对底盘动作，用编码器测量关节回位误差，再把相机测得的瓶身位置与雷达回波相互核对。白标高瓶复测得到前向 32.39 cm、左向 0.12 cm、高度 12.42 cm 的瓶身点，三帧最大偏差为 2.5 mm。')
sub('原始材料索引')
cap('以“小车实验证据/109_20261212”为根目录，J 表示 joint_check_01 子目录。地面行驶视频归入 E02，桌面识别视频归入 E05。')
tab([['编号','对应的实测材料'],['E01','identity.json、20261212_015935.json、keyboard-check.txt'],['E02','movement-summary.json、drive_1212_*、movement_1212.mp4'],['E03','arm_config.json、J/E03-桌面点动.csv、J/E03-jaw-1545.txt、J/E03-wrist-1547.txt'],['E04','20261212_102231、20261212_102501、J/20261212_152106 中的 map.pgm 与 map.yaml'],['E05','J/E05_table_run*、J/E05_table_video/bottle_live.mp4、J/E05_probe_A、J/E05_probe_B'],['E06','J/E06-mission-check-live.txt、J/E06-static-table-*.txt、J/live_grid_06 与 J/live_grid_06_second']],[.7,5.8],10.2,23)
sub('个人贡献与自评')
cap('每位成员独立填写本人负责的任务、具体操作与结果，列出对应证据编号，自评分采用百分制。')
tab([['姓名与学号','负责模块','实际贡献及证据编号','自评 / 100'],['','','',''],['','','',''],['','','',''],['','','','']],[1.33,1.27,2.89,1.01],10,30)
cap('参考《新车从零完整操作手册》第 15 至 21 章及第 23 章第 5 节。配套程序位于上手包 robot 目录。')
d.core_properties.title="校园垃圾捡拾机器人案例复现"
d.core_properties.author="第 3 组"
d.save(out)

