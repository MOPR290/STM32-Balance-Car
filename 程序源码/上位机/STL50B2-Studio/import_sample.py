"""Copy only the known live60.bin recording, never extract arbitrary ZIP paths."""
import hashlib
import pathlib
import sys
import zipfile

SAMPLE = pathlib.Path(__file__).resolve().parent / 'data' / 'live60.bin'
DIGEST = '11474f0afbaf9bf8e9c5a4409d803e7d37cdf674e0c01f2e83bc9406dec55157'


def load_sample(path):
    with zipfile.ZipFile(path) as archive:
        info, = [f for f in archive.infolist() if f.filename.endswith('/live60.bin')
                 and f.file_size == 1003403]
        data = archive.read(info)
    if hashlib.sha256(data).hexdigest() != DIGEST:
        raise ValueError('live60.bin 校验失败')
    return data


if __name__ == '__main__':
    data = load_sample(sys.argv[1])
    SAMPLE.parent.mkdir(exist_ok=True)
    with SAMPLE.open('xb') as out:
        out.write(data)
    print(SAMPLE)
