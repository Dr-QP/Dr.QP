FROM ubuntu:26.04@sha256:a8417def3fc37c2d8cf513fe69ef871d415a45a27847779fae461c5047710edd

RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        ser2net && \
    rm -rf /var/lib/apt/lists/*

# Shell form is required: the startup sequence chains commands with `&&`,
# which JSON exec notation cannot express.
# hadolint ignore=DL3025
CMD echo -n "Starting " && \
    ser2net -v && \
    ls /dev/tty* && \
    cat /etc/ser2net.yml && \
    ser2net -d -c /etc/ser2net.yml
