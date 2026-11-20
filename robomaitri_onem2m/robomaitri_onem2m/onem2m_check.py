#!/usr/bin/env python3
"""Show what is in the CSE(s) and prove the access rules, while the fleet is running.

  ros2 run robomaitri_onem2m onem2m_check                 (one CSE, Steps 1-4)
  ros2 run robomaitri_onem2m onem2m_check --zones         (Step 5: IN-CSE + zone MN-CSEs)
  ros2 run robomaitri_onem2m onem2m_check http://127.0.0.1:8080 cse-in

Read-only for the robots' data: every "should be denied" test only tries to read or change
something and expects the CSE to answer 403.
"""
import sys

from robomaitri_onem2m.onem2m import (GROUP_PATH, STATUS_TYPE, TY_AE, OneM2MClient, OneM2MError,
                                      load_zones)


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    zones = None
    if '--zones' in sys.argv:
        i = sys.argv.index('--zones')
        nxt = sys.argv[i + 1] if i + 1 < len(sys.argv) and not sys.argv[i + 1].startswith('--') else 'true'
        if nxt in args:
            args.remove(nxt)
        zones = load_zones(nxt)
    url = args[0] if args else (zones['in']['url'] if zones else 'http://127.0.0.1:8080')
    cse = args[1] if len(args) > 1 else (zones['in']['cse'] if zones else 'cse-in')
    admin = OneM2MClient(url, cse, 'CAdmin')
    robots = [p.split('/')[-1] for p in admin.discover(cse, ty=TY_AE, lbl='role:robot')]
    print(f'\nRobots found by discovery on {cse} (label role:robot): {robots}')
    if len(robots) < 2:
        print('Need at least two robots running (cooperation.launch.py transport:=onem2m).')
        return

    # where each robot's status/inbox live (its own CSE in zone mode)
    home = {}
    for r in robots:
        if zones:
            lbl = admin.retrieve(f'{cse}/{r}')['m2m:ae'].get('lbl', [])
            zone = next((x.split(':', 1)[1] for x in lbl if x.startswith('zone:')), None)
            z = zones['zones'][zone]
            home[r] = (zone, z['url'], z['cse'])
        else:
            home[r] = (None, url, cse)

    if zones:
        print('Zones:', ', '.join(f'{n}={zz["cse"]} ({zz["url"]})' for n, zz in zones['zones'].items()),
              f'| IN-CSE {cse} ({url})')
        csrs = admin.discover(cse, ty=16)
        print(f'MN-CSEs registered to {cse}: {[c.split("/")[-1] for c in csrs]}')
    else:
        try:
            grp = admin.retrieve(f'{cse}/{GROUP_PATH}')['m2m:grp']
            print(f'Group {GROUP_PATH}: {grp["cnm"]} member inbox(es)  (broadcast = 1 POST to .../fopt)')
        except OneM2MError:
            print(f'Group {GROUP_PATH}: not there (start fleet_monitor with transport:=onem2m)')

    for r in robots:
        zone, zurl, zcse = home[r]
        local_admin = OneM2MClient(zurl, zcse, 'CAdmin')
        ae = local_admin.retrieve(f'{zcse}/{r}')['m2m:ae']
        poa = ae.get('poa', ['?'])[0]
        where = f'zone {zone} on {zcse}' if zones else zcse
        print(f'  {r:8} {where}, reachable at {poa}  ({"MQTT" if poa.startswith("mqtt") else "HTTP"} binding)')
        f = local_admin.retrieve(f'{zcse}/{r}/status')[STATUS_TYPE]
        print(f'  {r:8} status <{STATUS_TYPE}>: state={f.get("rst")} pos=({f.get("px")}, {f.get("py")}) '
              f'route={f.get("rte")} load={f.get("ld")}/{f.get("cap")} battery={f.get("bat")}')

    a, b = robots[0], robots[1]
    _, burl, bcse = home[b]
    ra = OneM2MClient(burl, bcse, f'C{a}')          # robot a talking to robot b's CSE
    ra_in = OneM2MClient(url, cse, f'C{a}')
    intruder = OneM2MClient(burl, bcse, 'Cintruder')
    tests = [
        (f'{a} reads {b} status', True, lambda: ra.retrieve(f'{bcse}/{b}/status')),
        (f'{a} discovers robots', True, lambda: ra_in.discover(cse, ty=TY_AE, lbl='role:robot')),
        (f'{a} changes {b} status', False, lambda: ra.update(f'{bcse}/{b}/status', STATUS_TYPE, {'rst': 'HACKED'})),
        (f'{a} reads {b} inbox messages', False, lambda: ra.retrieve(f'{bcse}/{b}/inbox?rcn=4')),
        (f'{a} subscribes to {b} inbox', False, lambda: ra.create(
            f'{bcse}/{b}/inbox', 23, 'm2m:sub', {'rn': 'spy', 'nu': ['http://127.0.0.1:1'], 'nct': 1},
            ok_if_exists=False)),
        ('intruder discovers robots', False, lambda: OneM2MClient(url, cse, 'Cintruder').discover(
            cse, ty=TY_AE, lbl='role:robot') or (_ for _ in ()).throw(OneM2MError(403, '4103', 'empty result'))),
        (f'intruder reads {b} status', False, lambda: intruder.retrieve(f'{bcse}/{b}/status')),
        (f'intruder posts into {b} inbox', False, lambda: intruder._req(
            'POST', f'{bcse}/{b}/inbox', {'m2m:cin': {'con': '{}'}}, 4)),
    ]
    if zones:
        zb = zones['zones'][home[b][0]]
        tests.insert(2, (f'{a} reads {b} status via IN-CSE', True,
                         lambda: ra_in.retrieve(f'~/{zb["csi"]}/{zb["cse"]}/{b}/status')))
    else:
        tests.insert(5, (f'{a} edits the fleet group', False,
                         lambda: OneM2MClient(url, cse, f'C{a}').update(f'{cse}/{GROUP_PATH}', 'm2m:grp', {'mid': []})))
    print('\nAccess control (enforced by the CSE):')
    ok_all = True
    for name, expect_ok, fn in tests:
        try:
            fn()
            got_ok, detail = True, 'allowed'
        except OneM2MError as e:
            got_ok, detail = False, f'denied ({e.status} rsc {e.rsc})'
        good = got_ok == expect_ok
        ok_all &= good
        print(f'  [{"PASS" if good else "FAIL"}] {name:38} -> {detail}   (expected {"allowed" if expect_ok else "denied"})')
    print('\nAll access rules behave as designed.\n' if ok_all else '\nSOME RULES DID NOT BEHAVE AS EXPECTED.\n')


if __name__ == '__main__':
    main()