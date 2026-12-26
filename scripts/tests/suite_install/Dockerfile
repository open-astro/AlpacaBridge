# The hosts for scripts/tests/suite_install/run.sh: a Debian 13 with systemd, a
# fake AlpacaBridge package installed, and a small signed apt repository of fake
# packages. "new" has only AlpacaBridge, "complete" has all three parts and the
# settings of somebody who used them. docker-clean goes, because a real computer
# has nothing that empties apt's cache. Nothing here is shipped.
# Pinned by digest (multi-arch index); Dependabot moves it (.github/dependabot.yml).
FROM debian:trixie@sha256:db311a288aef4e4e0a3c2c1de9a948150774c7a16ac449fc117c899faff8902c AS new
RUN apt-get update && apt-get install -y --no-install-recommends \
    systemd systemd-sysv dbus polkitd procps python3 dpkg-dev apt-utils gnupg openssl ca-certificates shellcheck \
    && rm -rf /var/lib/apt/lists/* /etc/apt/sources.list.d/* /etc/apt/sources.list /etc/apt/apt.conf.d/docker-clean
COPY serve.py make_repos.sh make_settings.sh /t/
RUN bash /t/make_repos.sh
# What makes systemd shut down in order, for `docker stop`.
STOPSIGNAL SIGRTMIN+3
CMD ["/sbin/init"]

FROM new AS complete
RUN bash /t/make_settings.sh && \
    dpkg -i /t/repos/base/pool/*.deb /t/repos/debian/pool/*.deb && rm -f /t/events
