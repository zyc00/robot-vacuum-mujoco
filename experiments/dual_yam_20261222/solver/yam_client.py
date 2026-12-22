"""Copy this standalone client into the isolated solver checkout."""
import base64
import json
from pathlib import Path
import urllib.error
import urllib.request


class Client:
    def __init__(self, connection='connection.json'):
        self.url = json.loads(Path(connection).read_text())['url']

    def call(self, command, **kwargs):
        req = urllib.request.Request(self.url, data=json.dumps({'command': command, **kwargs}).encode(),
                                     headers={'Content-Type': 'application/json'})
        try:
            with urllib.request.urlopen(req, timeout=180) as response:
                payload = json.load(response)
        except urllib.error.HTTPError as exc:
            payload = json.load(exc)
        if not payload['ok']:
            raise ValueError(payload['error'])
        return payload['result']

    def render(self, path='view.png', view='overview'):
        data = self.call('render', view=view)
        Path(path).write_bytes(base64.b64decode(data['png_base64']))
        return str(Path(path).resolve())


if __name__ == '__main__':
    import sys
    client = Client()
    print(json.dumps(client.call(sys.argv[1] if len(sys.argv) > 1 else 'info',
                                 **(json.loads(sys.argv[2]) if len(sys.argv) > 2 else {})), indent=2))
