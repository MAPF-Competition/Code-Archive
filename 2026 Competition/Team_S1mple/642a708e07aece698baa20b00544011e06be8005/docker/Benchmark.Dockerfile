ARG BASE_IMAGE=pytorch/pytorch:2.5.1-cuda11.8-cudnn9-devel
FROM ${BASE_IMAGE}

COPY apt.txt /tmp/apt.txt
COPY pip.txt /tmp/pip.txt

RUN if [ -s /tmp/apt.txt ]; then \
        apt-get update \
        && xargs -r -a /tmp/apt.txt apt-get install --yes --no-install-recommends \
        && rm -rf /var/lib/apt/lists/*; \
    fi

RUN if [ -s /tmp/pip.txt ]; then \
        python3 -m pip install --no-cache-dir -r /tmp/pip.txt; \
    fi

COPY . /MAPF/codes
WORKDIR /MAPF/codes

RUN chmod +x ./compile.sh ./RunInDocker.sh ./scripts/*.sh
