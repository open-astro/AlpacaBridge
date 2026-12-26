# The host for scripts/tests/suite_install/run.sh: a Debian 13 with systemd,
# a fake AlpacaBridge package installed, and a small signed apt repository of
# fake packages. Nothing here is shipped.
# Pinned by digest (multi-arch index); Dependabot moves it (.github/dependabot.yml).
FROM debian:trixie@sha256:db311a288aef4e4e0a3c2c1de9a948150774c7a16ac449fc117c899faff8902c
RUN apt-get update && apt-get install -y --no-install-recommends \
    systemd systemd-sysv dbus polkitd python3 dpkg-dev apt-utils gnupg openssl ca-certificates shellcheck \
    && rm -rf /var/lib/apt/lists/* /etc/apt/sources.list.d/* /etc/apt/sources.list
COPY serve.py make_repos.sh /t/
RUN bash /t/make_repos.sh
CMD ["/sbin/init"]
