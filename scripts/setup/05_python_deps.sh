#!/usr/bin/env bash
# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
# Step 5: Python packages for the mission layer (the AI engines' SDKs, lidar tiles).
# 第 5 步：任务层用到的 Python 包（Claude API 客户端）。
#
# Installed with pip into ~/.local, like PX4's own Python tools, so that the
# ROS 2 nodes (run by /usr/bin/python3) can import them. Pinned in versions.env.
# 装在 ~/.local，与 PX4 的 Python 工具一致，这样 ROS 2 节点可以直接 import。
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/../versions.env"

echo "==> Installing anthropic==${ANTHROPIC_SDK_VERSION} / 安装 Claude API SDK"
pip install --user --break-system-packages "anthropic==${ANTHROPIC_SDK_VERSION}"

echo "==> Installing google-genai==${GOOGLE_GENAI_SDK_VERSION} (the Gemini engine)"
pip install --user --break-system-packages "google-genai==${GOOGLE_GENAI_SDK_VERSION}"

# Shadow Ubuntu's python3-brotli 1.1.0, which httpx2 cannot use (see versions.env).
# 用新版 Brotli 覆盖 Ubuntu 自带的 1.1.0。
echo "==> Installing Brotli==${BROTLI_VERSION}"
pip install --user --break-system-packages "Brotli==${BROTLI_VERSION}"

# Reading the open lidar's tiles for the site prior (wukong_mission.lidar_prior).
# 读取开放激光雷达瓦片，用于站点先验。
echo "==> Installing laspy==${LASPY_VERSION} lazrs==${LAZRS_VERSION}"
pip install --user --break-system-packages "laspy==${LASPY_VERSION}" "lazrs==${LAZRS_VERSION}"

python3 -c "import laspy; print('laspy', laspy.__version__, '/ LAZ', [b.name for b in laspy.LazBackend.detect_available()])"
python3 -c "import anthropic, pydantic, brotli; print('anthropic', anthropic.__version__, '/ pydantic', pydantic.VERSION, '/ brotli', brotli.__version__)"
python3 -c "import google.genai; print('google-genai', google.genai.__version__)"
echo "==> Done. Put your API key in .env as ANTHROPIC_API_KEY (see .env.example);"
echo "    for the Gemini engine also GEMINI_API_KEY, and WUKONG_ENGINE=gemini to use it."
echo "    完成。把 API 密钥写进 .env 的 ANTHROPIC_API_KEY（参考 .env.example）。"
