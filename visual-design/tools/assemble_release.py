"""Reassemble verified transport parts into native release files. Manual use only."""
import hashlib
import json
import os
from pathlib import Path
import tempfile
import urllib.parse
import urllib.request
from datetime import datetime, timedelta, timezone


def file_hash(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def safe_name(name):
    if not name or name in ('.', '..') or '/' in name or '\\' in name:
        raise ValueError('Expected a simple asset filename')
    return name


def assemble(model, download, folder):
    target = folder / safe_name(model['name'])
    if target.exists():
        raise FileExistsError(target.name)
    parts = model['parts']
    if not parts or sum(p['size'] for p in parts) != model['size']:
        raise ValueError('Part sizes do not match model size')
    if len({safe_name(p['name']) for p in parts}) != len(parts):
        raise ValueError('Duplicate part names')
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(dir=folder, delete=False) as output:
            temporary = Path(output.name)
            full_hash = hashlib.sha256()
            for part in parts:
                digest = hashlib.sha256()
                size = 0
                with download(part) as source:
                    for block in iter(lambda: source.read(1024 * 1024), b''):
                        size += len(block)
                        if size > part['size']:
                            raise ValueError('Part exceeds expected size')
                        output.write(block)
                        digest.update(block)
                        full_hash.update(block)
                if size != part['size'] or digest.hexdigest() != part['sha256']:
                    raise ValueError('Part integrity mismatch: ' + part['name'])
            if full_hash.hexdigest() != model['sha256']:
                raise ValueError('Reassembled model hash mismatch')
        # Atomic exclusive creation: never replace an existing local file.
        os.link(temporary, target)
        return target
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def publication_window():
    stamp = datetime.now(timezone.utc).astimezone(timezone(timedelta(hours=9)))
    minutes = stamp.hour * 60 + stamp.minute
    if not (minutes >= 615 or minutes <= 80):
        raise RuntimeError('Outside authorized JST publication window')


def main(manifest_path):
    manifest = json.loads(Path(manifest_path).read_text())
    repository = 'haolin-ou/duck-visual-design-study'
    if manifest['repository'] != repository or os.environ.get('GITHUB_REPOSITORY') != repository:
        raise ValueError('Unexpected repository')
    token = os.environ['GH_TOKEN']
    base = '/repos/' + repository

    def request_api(path, body=None, method=None):
        request = urllib.request.Request('https://api.github.com' + path,
            data=None if body is None else json.dumps(body).encode(), method=method,
            headers={'Authorization': 'Bearer ' + token, 'Accept': 'application/vnd.github+json',
                     'User-Agent': 'verified-model-assembly'})
        with urllib.request.urlopen(request, timeout=60) as response:
            data = response.read()
            return json.loads(data) if data else None

    publication_window()
    repo = request_api(base)
    if repo['private'] or repo['owner']['id'] != manifest['owner_id']:
        raise ValueError('Expected public repository and authorized owner')
    release_path = base + '/releases/' + str(manifest['release_id'])
    release = request_api(release_path)
    if release['tag_name'] != manifest['tag'] or release['draft']:
        raise ValueError('Unexpected release')
    upload_url = release['upload_url'].split('{')[0]
    if urllib.parse.urlsplit(upload_url).hostname != 'uploads.github.com':
        raise ValueError('Unexpected upload host')

    def assets():
        return {a['name']: a for a in request_api(release_path + '/assets?per_page=100')}

    def matches(asset, expected):
        return (asset['state'] == 'uploaded' and asset['size'] == expected['size']
                and asset.get('digest') == 'sha256:' + expected['sha256'])

    with tempfile.TemporaryDirectory() as folder:
        for model in manifest['models']:
            current = assets()
            if model['name'] in current:
                if not matches(current[model['name']], model):
                    raise ValueError('Existing native asset differs; refusing overwrite')
                print('Already verified:', model['name'], flush=True)
                continue
            for part in model['parts']:
                if part['name'] not in current or not matches(current[part['name']], part):
                    raise ValueError('Transport part missing or not verified: ' + part['name'])

            def download(part):
                url = current[part['name']]['browser_download_url']
                expected_prefix = 'https://github.com/' + repository + '/releases/download/'
                if not url.startswith(expected_prefix):
                    raise ValueError('Unexpected public asset URL')
                # Public download: no credential headers follow storage redirects.
                return urllib.request.urlopen(url, timeout=120)

            path = assemble(model, download, Path(folder))
            publication_window()
            with path.open('rb') as body:
                request = urllib.request.Request(upload_url + '?name=' + urllib.parse.quote(model['name']), data=body,
                    headers={'Authorization': 'Bearer ' + token, 'Content-Type': 'application/octet-stream',
                             'Content-Length': str(model['size']), 'User-Agent': 'verified-model-assembly'}, method='POST')
                with urllib.request.urlopen(request, timeout=300) as response:
                    asset = json.load(response)
            if not matches(asset, model):
                raise ValueError('Native upload verification failed')
            print('Native model verified:', model['name'], model['size'], flush=True)

    current = assets()
    if not all(m['name'] in current and matches(current[m['name']], m) for m in manifest['all_models']):
        raise ValueError('Not all six native models are verified')
    publication_window()
    # Only these temporary, fully verified transport parts may be removed.
    for model in manifest['models']:
        for part in model['parts']:
            asset = current.get(part['name'])
            if asset is not None:
                if not matches(asset, part):
                    raise ValueError('Unexpected transport asset; refusing deletion')
                request_api(base + '/releases/assets/' + str(asset['id']), method='DELETE')
    request_api(release_path, method='PATCH', body={'prerelease': False,
        'body': 'Six recovered editable native Blender scenes (516,415,104 bytes), all verified by SHA-256. Packed reference pictures removed, render paths made relative, native compression applied, and object/mesh/vertex/scene/action counts retained after reopening in Blender 4.5.4 LTS. See provenance.json for source hashes and changes. Temporary transport parts were reassembled and removed only after all native files verified. Visual concept/pose files only: no new physics, hardware, upstream robot assembly or original reference artwork.'})
    print('All six native models verified; temporary transport parts removed.', flush=True)


if __name__ == '__main__':
    import sys
    main(sys.argv[1])
