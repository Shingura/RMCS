#!/usr/bin/env bash

set -euo pipefail

default_mirror="https://mirrors.tuna.tsinghua.edu.cn/ubuntu"
default_proxy="http://127.0.0.1:7890"

read -r -p "[1] 配置 Ubuntu APT 镜像源（回车默认使用 TUNA）：" input_mirror
ubuntu_mirror="${input_mirror:-${default_mirror}}"
ubuntu_mirror="${ubuntu_mirror%/}"

if [[ -f /etc/apt/sources.list.d/ubuntu.sources ]]; then
    sudo sed -i "s#^URIs:.*#URIs: ${ubuntu_mirror}/#" /etc/apt/sources.list.d/ubuntu.sources
elif [[ -f /etc/apt/sources.list ]]; then
    sudo sed -i \
        -e "s#https\?://[[:alnum:].-]*archive\.ubuntu\.com/ubuntu#${ubuntu_mirror}#g" \
        -e "s#https\?://security\.ubuntu\.com/ubuntu#${ubuntu_mirror}#g" \
        /etc/apt/sources.list
fi
printf '配置 APT 镜像源为：%s\n' "${ubuntu_mirror}"

read -r -p "[2] 配置终端与 APT 代理（回车默认使用 ${default_proxy}）：" input_proxy
proxy="${input_proxy:-${default_proxy}}"
all_proxy="${proxy/#https:\/\//socks5://}"
all_proxy="${all_proxy/#http:\/\//socks5://}"

sudo install -d -m 0755 /etc/apt/apt.conf.d
sudo tee /etc/apt/apt.conf.d/80proxy >/dev/null <<EOF_PROXY
Acquire::http::Proxy "${proxy}";
Acquire::https::Proxy "${proxy}";
EOF_PROXY

zshrc_file="${HOME}/.zshrc"
proxy_block_start="# >>> RMCS terminal proxy >>>"
proxy_block_end="# <<< RMCS terminal proxy <<<"

touch "${zshrc_file}"
sed -i "/^${proxy_block_start}$/,/^${proxy_block_end}$/d" "${zshrc_file}"
cat >>"${zshrc_file}" <<EOF_ZSH_PROXY
${proxy_block_start}
export http_proxy="${proxy}"
export https_proxy="${proxy}"
export ALL_PROXY="${all_proxy}"
${proxy_block_end}
EOF_ZSH_PROXY
printf '配置终端与 APT 镜像源代理为：%s\n' "${proxy}"

sudo apt-get update
