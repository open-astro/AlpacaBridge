#!/bin/bash
# Runs once, while the image "complete" is built: the settings of the three parts, as their packages and a user
# leave them, with their owners and modes, and the directories beside them that hold no settings.
set -euo pipefail

file() { # file <owner> <mode> <path>
    install -D -o "$1" -g "$1" -m "$2" /dev/null "$3"
    echo "$3 of the user" >"$3"
}
for user in alpacabridge openastroara openastro-guider; do
    useradd --system --user-group --home-dir "/var/lib/$user" "$user"
    install -d -o "$user" -g "$user" "/var/lib/$user"
done

file alpacabridge 644 /var/lib/alpacabridge/config/registered_devices.json
file alpacabridge 600 "/var/lib/alpacabridge/config/drivers/a mount.json"
ln -s /usr/share/alpacabridge/web /var/lib/alpacabridge/web

file openastroara 600 /var/lib/openastroara/profile.json
file openastroara 644 /var/lib/openastroara/openastroara.db
file openastroara 644 /var/lib/openastroara/sequences/first.json
file openastroara 640 /var/lib/openastroara/.local/share/NINA/hidden
file openastroara 644 /var/lib/openastroara/frames/night.fits
file openastroara 644 /var/lib/openastroara/logs/server.log
ln -s sequences/first.json /var/lib/openastroara/last-sequence
chown -hR alpacabridge: /var/lib/alpacabridge
chown -hR openastroara: /var/lib/openastroara
install -d -o root -g openastroara -m 750 /etc/openastroara
file root 640 /etc/openastroara/server.env
echo OPENASTROARA_PORT=5555 >/etc/openastroara/server.env

file openastro-guider 600 /var/lib/openastro-guider/.OpenAstroPHD2
file openastro-guider 644 /var/lib/openastro-guider/.openastro-guider/darks_defects/PHD2_dark_lib_1.fit
file openastro-guider 644 /var/lib/openastro-guider/PHD2/guide.log
chown -hR openastro-guider: /var/lib/openastro-guider
