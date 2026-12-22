# 用本地 Codex 测试不同模型

这套入口直接运行 `codex exec --model inkling-2-mini`，由 Codex 提供工具调用、终端、图像查看和 coding-agent 循环。模型编写控制器并通过 API 试验双臂 YAM；host 负责预算、物理、冻结代码、最终评分和独立动作回放。**不需要为已经能通过 Codex 调用的 inkling 另起服务。**

默认从你本机 `$CODEX_HOME/config.toml`（通常为 `~/.codex/config.toml`）继承模型连接配置，创建全新的 Codex 会话；不使用仓库里的旧控制器。模型名原样传入，不自动换模型。这里没有 inkling 的预先测评结果：本次验证使用了固定测试程序，真实模型由你本地运行。

## Clone 后先跑通

隔离后端要求 **Linux + bubblewrap**，可在支持用户命名空间的 WSL2 环境运行。Python 3.10–3.12。`codex` 已在 PATH 中且本机能够调用目标模型；本项目验证所用 CLI 为 `codex-cli 0.179.0`，`doctor` 会检查所需参数是否存在。

```bash
git clone https://github.com/zyc00/robot-vacuum-mujoco.git
cd robot-vacuum-mujoco

# Ubuntu / Debian：已有依赖时可跳过。
sudo apt-get install bubblewrap libegl1

python3 -m venv .venv-harness
.venv-harness/bin/python -m pip install -r requirements-harness.txt

# 仅检查依赖、CLI 和隔离，不请求模型，也不验证 GPU 渲染。
.venv-harness/bin/python -m robot_bench.agent_harness doctor --renderer egl

# 真正调用本地 inkling：一个任务、120 秒开发、最多 3 次 reset。
.venv-harness/bin/python -m robot_bench.agent_harness run \
  --model inkling-2-mini --smoke --renderer egl \
  --output .cache/inkling-smoke-01
```

`egl` 使用 MuJoCo 原生画面，需要可用的 EGL/OpenGL 驱动；不要求安装 Omniverse。快速测试只检查连接和流程，预算很短，不能用来判断模型的完整解题能力。命令会先发一个很小的可用性请求，再启动真正的开发会话。

如果只想看配置，不发请求：

```bash
.venv-harness/bin/python -m robot_bench.agent_harness run \
  --model inkling-2-mini --smoke --renderer egl --dry-run
```

正式测试去掉 `--smoke`，并使用新输出目录：

```bash
.venv-harness/bin/python -m robot_bench.agent_harness run \
  --model inkling-2-mini --renderer egl \
  --output .cache/inkling-full-01
```

默认十项任务，每个模型一次独立开发会话：**20 分钟开发、最多 80 次开发 reset**；随后冻结整个策略目录，十项各评一次，每项控制器最多运行 600 秒。最终阶段不再调用模型。开发超时会终止会话，但已保存的 `controller.py` 仍进入最终测试。

## 实时 RTX 模式

在 NVIDIA GPU + 相应驱动环境中安装额外 runtime，然后用同一入口的 `rtx` 渲染后端。物理依然是 contact-v2，RTX 同步真实模拟位姿，动作期间以 720p、目标 20 FPS 渲染；物理在两条动作之间暂停。实际速度取决于 GPU，目标帧率不等于性能保证。

```bash
.venv-harness/bin/python -m pip install -r requirements-rtx.txt
.venv-harness/bin/python -m robot_bench.agent_harness doctor --renderer rtx
.venv-harness/bin/python -m robot_bench.agent_harness run \
  --config configs/agent_harness/inkling-2-mini.json \
  --output .cache/inkling-rtx-01
```

RTX 模式下 agent 的 `c.render(...)` 获得光追图像。此批处理入口保存动作和轨迹；现有交互浏览器服务见 [双臂 benchmark 文档](dual_yam_benchmark.md)。EGL 与 RTX 的图像和运行速度不同，因此报告将它们视为不同评测协议。

最终操作可用现有脚本导出高质量视频（需 RTX runtime 和 `ffmpeg`），不重新调用模型：

```bash
PYTHONPATH=. .venv-harness/bin/python scripts/render_contact_agent.py \
  --run .cache/inkling-rtx-01/model_01_repeat_01/final/evaluation \
  --output-dir .cache/inkling-rtx-01/videos \
  --review-dir .cache/inkling-rtx-01/video-review
```

## 对比模型与重复实验

重复 `--model` 可在相同协议下顺序测试不同模型；将第二个名称替换为你本机可用的模型名：

```bash
.venv-harness/bin/python -m robot_bench.agent_harness run \
  --model inkling-2-mini --model YOUR_SECOND_CODEX_MODEL \
  --renderer egl --output .cache/model-comparison-01
```

或创建 JSON 配置，指定重复次数、任务子集和 reasoning effort：

```json
{
  "models": [
    {"model": "inkling-2-mini", "reasoning_effort": null}
  ],
  "repetitions": 3,
  "renderer": "egl",
  "budgets": {
    "development_seconds": 1200,
    "development_episodes": 80,
    "final_case_seconds": 600,
    "probe_seconds": 90
  }
}
```

传入 `--config path/to/plan.json`。`reasoning_effort: null` 使用模型默认值；显式 effort 必须得到该模型支持。不同 effort 独立列出。CLI `--model` 会覆盖配置中的整个 models 列表；`--smoke` 会覆盖任务、重复次数和相应预算。

每次 repetition 都重新开始 coding session。当前场景初始状态固定，重复实验衡量的是策略开发差异，**不是随机初始状态的泛化成功率**。当前观察包含位姿、接触、机制参数、IK 和 RGB，不是纯视觉 benchmark。

## 本地模型配置如何继承

继承项包括选中的 `model_provider`、其对应 `model_providers` 配置、`openai_base_url`、`chatgpt_base_url` 和 `model_catalog_json`。模型 catalog 会复制到该次私有 runtime，保留本地别名对应的工具及模态能力配置。自定义 provider 的 `env_key` 和 `env_http_headers` 引用的环境变量会传入进程，值不写入公共报告。默认 OpenAI 登录使用本机 `auth.json` 的只读挂载，或已有 `CODEX_API_KEY`。

不继承用户的 model 默认值、reasoning effort、个人指令、MCP、插件、hooks、历史会话和项目配置。当前入口不应用命名 profile；以本机直接 `codex --model inkling-2-mini` 所用的基础模型配置为准。catalog 建议使用绝对路径；CLI 可执行文件也应位于仓库外的正常安装目录中。

如果需要显式覆盖 provider，可在 plan 中写：

```json
{
  "models": [{"model": "inkling-2-mini"}],
  "renderer": "egl",
  "provider": {
    "base_url": "http://127.0.0.1:8000/v1",
    "wire_api": "responses",
    "env_key": "LOCAL_MODEL_TOKEN"
  }
}
```

无鉴权的本地服务可省略 `env_key`。这条可选路径要求兼容 Codex 的 Responses 流式工具调用；仅支持 Chat Completions 的端点不能直接使用。已有可用 Codex 配置的用户不用填写这一项。相关官方说明：[非交互执行](https://learn.chatgpt.com/docs/non-interactive-mode)、[模型 provider 配置](https://learn.chatgpt.com/docs/config-file/config-advanced)、[网关与模型 catalog](https://learn.chatgpt.com/docs/enterprise/connect-to-a-gateway)。

## 结果和隔离边界

每个输出目录包含以下文件：

| 路径 | 内容 |
|---|---|
| `manifest.json` | 解析后的 plan、版本、源文件哈希、协议 ID |
| `comparison.md` / `comparison.json` | 各模型完成次数、分数、状态和逐任务通过次数 |
| `results.json` | 所有模型 / repetition 的结构化结果 |
| `model_01_repeat_01/probe/result.json` | 指定模型的请求是否成功 |
| `model_01_repeat_01/development/evaluation/` | 开发动作、轨迹和实际结果 |
| `model_01_repeat_01/policy/` | 冻结的控制器及辅助文件 |
| `model_01_repeat_01/final/evaluation/` | 每项一次的独立最终动作和轨迹 |
| `model_01_repeat_01/final/replay_verification.json` | 独立重模拟与记录的一致性检查 |

模型不可用、认证失败、运行错误、无提交均不记作 `0/10`。`complete` 下的零分才表示完整完成评测但未通过任务。最终成功还要求控制器正常退出、未超时、未触发 API 拒绝；原始物理 success 也单独保留。回放不一致、源码或冻结策略改变会导致该次结果不进入完成分数。

报告只能比较相同 protocol ID 的行。协议记录源码、提示词、预算、CLI / 物理 / solver / 渲染依赖版本、平台与可获取的 NVIDIA GPU/驱动信息、渲染模式和模型连接配置的哈希。它不控制机器的后台负载，模型对比应在一致的硬件与负载条件下进行。请求的模型名可审计；如果你的网关内部改路由，本入口无法独立证明其后端模型身份。

独立工作目录内仅提供任务说明、API client 和连接；bubblewrap 隐藏仓库、历史结果和原有 Codex home，宿主文件只读，进程 PID 命名空间独立。最终复测将所有提交文件只读挂载；`scratch/` 用于截图和运行输出，每个最终任务重新创建为空目录，不纳入提交。`.git`、`__pycache__` 和连接文件也不纳入策略。网络仍共享，Codex 需要模型连接；这不是针对恶意代码的网络或凭据隔离系统。请在没有其他旧策略副本的专用账号/机器上做严格评测。

原始 Codex 事件与 stderr、连接信息及 provider 配置留在 git 忽略的 `.cache/` 中。汇总仅提取类型固定的状态、token 计数和评分，不导出模型推理内容；不要把整个运行目录直接上传到公开仓库。

Ctrl-C 保留已有记录。对原命令添加 `--resume` 可继续尚未开始的模型 / repetition；已中断或报错的 job 保持原样，重试须另选输出目录。配置、代码、依赖或物理发生变化时拒绝 resume；同一目录也拒绝并发写入。

多个运行目录可合并查看，仍按 protocol ID 分组：

```bash
.venv-harness/bin/python -m robot_bench.agent_harness report \
  .cache/model-comparison-01 .cache/model-comparison-02 \
  --output .cache/comparison-report
```

## 不调用模型的基础设施测试

```bash
ROBOT_HARNESS_INTEGRATION=1 .venv-harness/bin/python \
  -m unittest discover -s tests -p test_agent_harness.py -v
```

测试覆盖预算、模型路由继承、日志元数据筛选、超时、只读策略以及真实 MuJoCo / EGL / bubblewrap 下的两项独立重放。测试控制器故意不尝试解题，因此这些结果不作为任何模型的能力成绩。
