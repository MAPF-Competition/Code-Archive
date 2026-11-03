FROM ubuntu:jammy
ARG DEBIAN_FRONTEND=noninteractive
ARG APT_PROXY
ARG PIP_INDEX_URL
ARG PIP_TRUSTED_HOST
ENV PIP_INDEX_URL=${PIP_INDEX_URL}
ENV PIP_TRUSTED_HOST=${PIP_TRUSTED_HOST}

# If the APT_PROXY argument is passed, configure apt to use it
RUN if [ -n "$APT_PROXY" ]; then echo "Acquire::http::Proxy \"$APT_PROXY\";" > /etc/apt/apt.conf.d/00proxy; fi

RUN apt-get -qq update
RUN ["apt-get", "install", "--yes", "--no-install-recommends", "cmake","build-essential","libboost-all-dev","python3-pip","pybind11-dev"]
RUN apt-get -qq purge
RUN apt-get -qq clean

# Remove the proxy config so the resulting container works outside the cluster network
RUN rm -f /etc/apt/apt.conf.d/00proxy
COPY ./. /MAPF2024/codes/
WORKDIR /MAPF2024/codes/
RUN python3 -m pip install --upgrade --no-cache-dir pip setuptools wheel 
RUN python3 -m pip install -r pip.txt 
