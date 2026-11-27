#!/usr/bin/env bash
# The TLS files of the nodes' phone-app ports (HIL_TLS_DIR): a self-signed
# P-256 certificate, its key and a 128-bit token, in DIR (default
# ~/.config/hil-tls). Keeps files already there; delete them to make new ones.
# Prints the token to type into the app, and the fingerprint the app shows on
# its first connect.
#   tools/tls_setup.sh [DIR]
set -euo pipefail
dir=${1:-$HOME/.config/hil-tls}
umask 077
mkdir -p "$dir"
if [ ! -f "$dir/key.pem" ]; then
  openssl req -x509 -newkey ec -pkeyopt ec_paramgen_curve:prime256v1 -nodes -days 3650 \
    -subj /CN=hil-rig -addext subjectAltName=DNS:hil-rig \
    -keyout "$dir/key.pem" -out "$dir/cert.pem" 2>/dev/null
fi
[ -f "$dir/token" ] || openssl rand -hex 16 > "$dir/token"
echo "token:       $(cat "$dir/token")"
echo "fingerprint: $(openssl x509 -in "$dir/cert.pem" -noout -fingerprint -sha256 | cut -d= -f2)"
