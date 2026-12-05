#!/usr/bin/env python3
"""Check that each Pluto answers over the shared Wi-Fi before starting the swarm stack.

For every IP it opens TCP port 23 and asks ( MSP v1 ) for:
    7    firmware version string   ( the bridge needs expected_fc_version, e.g. 3.9.1 )
    101  status                    ( armed flag )
    110  analog                    ( battery volts; the bridge needs >= 3.70 V )
    109  altitude                  ( baro altitude, cm )
It sends nothing that arms or moves the drone. Close the Pluto app first: a drone takes one connection.

Usage:
    python pluto_link_check.py 192.168.137.78 192.168.137.94
Standard library only.
"""
import socket
import struct
import sys
import time


def frame ( cmd, payload=b'' ):
    body = bytes ( [ len ( payload ), cmd ] ) + payload
    checksum = 0
    for b in body:
        checksum ^= b
    return b'$M<' + body + bytes ( [ checksum ] )


def ask ( sock, cmd, timeout=1.0 ):
    sock.sendall ( frame ( cmd ) )
    end = time.monotonic ( ) + timeout
    buf = b''
    while time.monotonic ( ) < end:
        try:
            chunk = sock.recv ( 512 )
        except socket.timeout:
            continue
        if not chunk:
            break
        buf += chunk
        while True:
            i = buf.find ( b'$M>' )
            if i < 0 or len ( buf ) < i + 5:
                break
            size, code = buf [ i + 3 ], buf [ i + 4 ]
            if len ( buf ) < i + 6 + size:
                break
            data = buf [ i + 5:i + 5 + size ]
            checksum = 0
            for b in buf [ i + 3:i + 5 + size ]:
                checksum ^= b
            ok = checksum == buf [ i + 5 + size ]
            buf = buf [ i + 6 + size: ]
            if code == cmd and ok:
                return data
    return None


def check ( ip ):
    print ( f'== {ip}' )
    t0 = time.monotonic ( )
    try:
        sock = socket.create_connection ( ( ip, 23 ), timeout=3 )
    except OSError as exc:
        print ( f'   NOT REACHABLE: {exc}' )
        return False
    sock.settimeout ( 0.2 )
    good = True
    with sock:
        print ( f'   connected in {1000 * ( time.monotonic ( ) - t0 ):.0f} ms' )
        version = ask ( sock, 7 )
        print ( '   firmware   :', version.decode ( 'ascii', 'replace' ).strip ( '\x00 ' ) if version else 'no reply' )
        status = ask ( sock, 101 )
        if status and len ( status ) >= 10:
            boxes = struct.unpack_from ( '<I', status, 6 ) [ 0 ]
            print ( '   armed      :', bool ( boxes & 1 ) )
        else:
            print ( '   status     : no reply' ); good = False
        analog = ask ( sock, 110 )
        if analog and len ( analog ) >= 2:
            volts = struct.unpack_from ( '<H', analog, 0 ) [ 0 ] / 1000.0    # firmware reports millivolts
            print ( f'   battery    : {volts:.2f} V', '( LOW: bridge needs >= 3.70 V )' if volts < 3.70 else '' )
        else:
            print ( '   battery    : no reply' ); good = False
        alt = ask ( sock, 109 )
        if alt and len ( alt ) >= 4:
            print ( f'   baro alt   : {struct.unpack_from ( "<i", alt, 0 ) [ 0 ]} cm' )
        rtts = [ ]
        for _ in range ( 20 ):
            t = time.monotonic ( )
            if ask ( sock, 108 ) is not None:
                rtts.append ( 1000 * ( time.monotonic ( ) - t ) )
        if rtts:
            rtts.sort ( )
            print ( f'   round trip : median {rtts [ len ( rtts ) // 2 ]:.0f} ms, worst {rtts [ -1 ]:.0f} ms ( {len ( rtts )}/20 replies )' )
        else:
            print ( '   round trip : no replies' ); good = False
        if not version:
            good = False
    return good


def main ( ):
    ips = sys.argv [ 1: ]
    if not ips:
        sys.exit ( __doc__ )
    results = [ check ( ip ) for ip in ips ]
    print ( '\nALL DRONES ANSWER' if all ( results ) else '\nSOME DRONES DID NOT ANSWER FULLY' )


if __name__ == '__main__':
    main ( )
