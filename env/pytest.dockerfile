FROM niude:0.2

# 设置pip国内源
RUN pip config set global.index-url https://pypi.tuna.tsinghua.edu.cn/simple
RUN pip config set install.trusted-host pypi.tuna.tsinghua.edu.cn


RUN apt-get update && apt-get install -y \
    sshpass \
    curl 

RUN pip3 install --no-cache-dir --trusted-host files.pythonhosted.org --upgrade pip \
    setuptools \
    pytest \
    wheel \
    ipython \
    numpy \
    scipy \
    folium \
    matplotlib \
    pandas \
    scikit-learn \
    scikit-build \
    opencv-python \
    paramiko \
    flasgger \
    requests \
    fake-useragent==2.0.3 \
    googletrans==3.1.0a0 \
    lxml \
    bs4 \
    lxml \
    flask_cors \
    moviepy \
    keras \
    --ignore-installed blinker

CMD ["/bin/bash"]
