"""Prepare a local NoCloud disk using only Python and Windows OpenSSH."""
import gzip
import shutil
import struct
import subprocess
import textwrap
import uuid
from pathlib import Path


def make_seed(files):
    """16 MiB FAT16 volume. No host disk mounting or administrator access."""
    sectors = 32768
    disk = bytearray(sectors * 512)

    def put(offset, payload):
        disk[offset:offset + len(payload)] = payload

    put(0, b'\xeb\x3c\x90MSDOS5.0')
    # 2 sectors/cluster, 1 reserved sector, two FATs of 64 sectors, 512 root slots.
    put(11, struct.pack('<HBHBHHBHHHII', 512, 2, 1, 2, 512, sectors, 0xf8, 64, 32, 4, 0, 0))
    put(36, struct.pack('<BBBI11s8s', 128, 0, 0x29, 178012, b'CIDATA     ', b'FAT16   '))
    put(510, b'\x55\xaa')
    fat = bytearray(64 * 512)
    fat[:4] = b'\xf8\xff\xff\xff'
    root = 129 * 512
    data = 161 * 512
    put(root, b'CIDATA     \x08')
    cluster = 2
    for i, (short_name, filename, contents) in enumerate(files):
        # One VFAT long-name entry immediately before each 8.3 directory entry.
        checksum = 0
        for byte in short_name:
            checksum = (((checksum & 1) << 7) + (checksum >> 1) + byte) & 255
        name = (filename + '\0').encode('utf-16le').ljust(26, b'\xff')
        put(root + 32 * (2*i+1), b'A' + name[:10] + bytes([15, 0, checksum]) +
            name[10:22] + b'\0\0' + name[22:])
        text = contents.encode()
        put(root + 32 * (2*i+2), short_name + b'\x20' + b'\0'*14 +
            struct.pack('<HI', cluster, len(text)))
        for offset in range(0, len(text), 1024):
            put(data + (cluster-2)*1024, text[offset:offset+1024])
            end = offset + 1024 >= len(text)
            struct.pack_into('<H', fat, 2*cluster, 0xffff if end else cluster+1)
            cluster += 1
    put(512, fat)
    put(65*512, fat)
    return disk


def main():
    if not Path('flight-guest-v1').is_file():
        raise SystemExit('Run Install-CleanGuest.ps1 in a new local directory.')
    kernel, = Path('boot').glob('vmlinuz-*-generic')
    initrd = kernel.with_name(kernel.name.replace('vmlinuz-', 'initrd.img-'))
    if not initrd.is_file():
        raise SystemExit('Missing initrd matching the downloaded kernel.')
    with gzip.open(kernel) as src, Path('boot/Image').open('wb') as output:
        shutil.copyfileobj(src, output)
    shutil.copyfile(initrd, 'boot/initrd.img')
    for name in ('guest-identity', 'server-identity', 'known_hosts', 'seed.raw'):
        if Path(name).exists():
            raise SystemExit(f'Preserving existing guest material at {name}.')
    for name in ('guest-identity', 'server-identity'):
        subprocess.run(['ssh-keygen.exe', '-q', '-t', 'ed25519', '-N', '',
                        '-C', 'local-guest', '-f', name], check=True)
    user = Path('guest-identity.pub').read_text().strip()
    public = Path('server-identity.pub').read_text().strip()
    private = Path('server-identity').read_text().strip()
    Path('known_hosts').write_bytes(f'[127.0.0.1]:25196 {public}\n'.encode())
    userdata = f'''#cloud-config
hostname: cleanarm
manage_etc_hosts: true
ssh_deletekeys: true
ssh_keys:
  ed25519_private: |
{textwrap.indent(private, "    ")}
  ed25519_public: {public}
disable_root: true
ssh_pwauth: false
users:
  - name: uav
    lock_passwd: true
    shell: /bin/bash
    groups: [adm, sudo, video, audio, render]
    sudo: ALL=(ALL) NOPASSWD:ALL
    ssh_authorized_keys:
      - {user}
runcmd:
  - [mkdir, -p, /home/uav/Desktop]
  - [chown, uav:uav, /home/uav/Desktop]
  - [touch, /var/lib/flight-seed]
'''
    meta = f'instance-id: {uuid.uuid4()}\nlocal-hostname: cleanarm\n'
    disk = make_seed([(b'USER-D~1   ', 'user-data', userdata),
                      (b'META-D~1   ', 'meta-data', meta)])
    with open('seed.raw', 'xb') as output:
        output.write(disk)
    # Only NoCloud needs the server's private material. Keep the local disk private.
    Path('server-identity').unlink()
    print('Local NoCloud seed and matching host key pin created.')


if __name__ == '__main__':
    main()
