FROM python:3.11-slim

# 设置pip国内源
RUN pip config set global.index-url https://pypi.tuna.tsinghua.edu.cn/simple
RUN pip config set install.trusted-host pypi.tuna.tsinghua.edu.cn

RUN apt-get update && apt-get install -y \
    tmux \
    net-tools \
    htop \
    iputils-ping \
    iputils-clockdiff \
    openssh-server passwd \
    vim \
    autossh \
    mc \
    ncdu \
    git \
    wget \
    nmap \
    tree \
    ffmpeg \
    tcpdump \
    g++ \
    gcc \
    libc6-dev \
    make \
    pkg-config \
    gcc-aarch64-linux-gnu \
    g++-aarch64-linux-gnu \
    && rm -rf /var/lib/apt/lists/*

RUN apt-get update && apt-get install -y \
    gnupg \
    lsb-release \
    python3-pyparsing \
    python3-yaml \
    # python3-future \
    libgl1 \
    libglx0 \
    libglvnd0 \
    && rm -rf /var/lib/apt/lists/*

# WORKDIR /work

# COPY requirements.txt .
# RUN pip install -r requirements.txt

CMD ["/bin/bash"]
