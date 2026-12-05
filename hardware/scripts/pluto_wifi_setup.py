#!/usr/bin/env python3
"""Put one Pluto drone on a shared Wi-Fi network ( station + access point, MODE 3 ).

Run it while the laptop is connected to THIS drone's own Wi-Fi ( Pluto_xxxx ).
It sends the same commands as the documented telnet method:
    +++AT MODE 3
    +++AT STA <ssid> <password>
then prints whatever the drone answers. Power-cycle the drone afterwards.

Usage ( Windows PowerShell or cmd ):
    python pluto_wifi_setup.py "MyRouter" "mypassword"
    python pluto_wifi_setup.py --query          ( only show the drone's replies to MODE / STA )
    python pluto_wifi_setup.py --mode3          ( every session: switch a powered-on drone to MODE 3 )

Pluto 1.2 keeps the SSID / password but returns to MODE 2 at every power-up, so run --mode3 on each
drone after switching it on, and do NOT power-cycle it afterwards.

The SSID and password must not contain spaces: the command splits on spaces.
Standard library only; no install needed.
"""
import argparse
import socket
import sys
import time

DRONE_AP = ( '192.168.4.1', 23 )


def send ( sock, command, wait=1.5 ):
    sock.sendall ( ( command + '\r\n' ).encode ( 'ascii' ) )
    time.sleep ( wait )
    sock.settimeout ( 0.5 )
    reply = b''
    try:
        while True:
            chunk = sock.recv ( 1024 )
            if not chunk:
                break
            reply += chunk
    except socket.timeout:
        pass
    text = reply.decode ( 'ascii', errors='replace' ).strip ( )
    print ( f'> {command}\n{text or "( no reply )"}\n' )
    return text


def main ( ):
    p = argparse.ArgumentParser ( description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter )
    p.add_argument ( 'ssid', nargs='?' )
    p.add_argument ( 'password', nargs='?' )
    p.add_argument ( '--query', action='store_true', help='only ask the drone for its current MODE / STA settings' )
    p.add_argument ( '--mode3', action='store_true', help='only send MODE 3 ( SSID / password already stored )' )
    a = p.parse_args ( )
    if not ( a.query or a.mode3 ) and ( not a.ssid or not a.password ):
        p.error ( 'give the SSID and password, or --query / --mode3' )
    for value in ( a.ssid or '', a.password or '' ):
        if ' ' in value:
            sys.exit ( 'SSID and password must not contain spaces' )

    try:
        sock = socket.create_connection ( DRONE_AP, timeout=5 )
    except OSError as exc:
        sys.exit ( f'Cannot reach {DRONE_AP [ 0 ]}:{DRONE_AP [ 1 ]} ( {exc} ). '
                   'Is the laptop connected to this drone\'s own Wi-Fi, and is the Pluto app closed?' )
    with sock:
        if a.query:
            send ( sock, '+++AT MODE' )
            send ( sock, '+++AT STA' )
            return
        if a.mode3:
            send ( sock, '+++AT MODE 3' )
            send ( sock, '+++AT STA' )
            print ( 'Done. Do NOT power-cycle the drone. Reconnect the laptop to its normal Wi-Fi; '
                    'the drone should appear in the hotspot client list within a minute.' )
            return
        send ( sock, '+++AT MODE 3' )
        send ( sock, f'+++AT STA {a.ssid} {a.password}' )
    print ( 'Done. Do NOT power-cycle the drone ( MODE resets to 2 ). Reconnect the laptop to its normal Wi-Fi and look for the drone in the hotspot client list.' )


if __name__ == '__main__':
    main ( )
