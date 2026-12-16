# 组内接入包

本组私有仓库已经把 `.local` 展开并纳入版本管理，直接克隆即可使用，通常不需要本目录的解锁流程。以下方式用于公开镜像、单独拿到的 ZIP，或需要从 `records-*.bin` 恢复原始分卷时。

| 文件 | 用途 |
|---|---|
| `group3.bin` | 还原车辆、串口、板卡登记表，两版课程操作手册、板卡登录指南、随车说明及历史配置 |
| `records-01.bin` 到 `records-06.bin` | 还原 1,960 份现场资料与源码快照，包括 12 月 12 日和 15 日的实验记录、四批车载录像及识别数据、手机原片、照片和调试记录 |
| [open_team.py](../tools/open_team.py) | 核对 AES-256-GCM 认证信息和分卷摘要，将资料还原到本机 `.local` |
| [prepare_team.py](../tools/prepare_team.py) | 生成本机控制工具，核对车端文件和录像依赖摘要 |
| [team.ps1](../tools/team.ps1) | `Login` 密码登录、`Enroll` 登记本机公钥、`Check` 核对车端部署、`-Module` 运行模块 |

完整还原命令在仓库根目录执行。示例将解锁文件放在仓库的上一级目录。

~~~powershell
python -m pip install cryptography
python tools/open_team.py "..\DL_CAR_组内解锁.key" --records
.\tools\team.ps1 -Action Login
~~~

只需接车可省去 `--records`。组内解锁文件只用于打开资料，已归档在 GitHub Release 的 `DL_CAR_group3_unlock.key`，不会进入 Git 工作树；私有仓库已经包含还原后的 `.local`，组员直接克隆即可。小车按当前课堂账号认证，个人 SSH 私钥由每台电脑自行生成，推理令牌由车端按需向课堂板卡申请。

可运行 `python tools/test_team.py`，用临时数据复核解锁失败、配置冲突、分卷路径、现场录像留存及文件校验。测试完全在本机运行。
