# The host for scripts/tests/suite_install/run.sh: a Debian 13 with systemd,
# a fake AlpacaBridge package installed, and a small signed apt repository of
# fake packages. Nothing here is shipped.
FROM debian:trixie
RUN apt-get update && apt-get install -y --no-install-recommends \
    systemd systemd-sysv dbus polkitd python3 dpkg-dev apt-utils gnupg openssl ca-certificates shellcheck \
    && rm -rf /var/lib/apt/lists/* /etc/apt/sources.list.d/* /etc/apt/sources.list
COPY serve.py make_repos.sh /t/
RUN bash /t/make_repos.sh
CMD ["/sbin/init"]
