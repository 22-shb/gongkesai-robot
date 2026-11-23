"""Offline evidence, never writes the field calibration file."""
import argparse
import json
from pathlib import Path
import cv2
import numpy as np
from detection import detect_targets


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('photos', nargs=2)
    parser.add_argument('--output', default=str(Path(__file__).parent / '验证结果'))
    args = parser.parse_args()
    out = Path(args.output)
    out.mkdir(parents=True, exist_ok=True)
    report = []
    expected = ({1: 0, 2: 1, 3: 1}, {1: 1, 2: 1, 3: 0})
    for i, path in enumerate(args.photos):
        original = cv2.imdecode(np.fromfile(path, np.uint8), cv2.IMREAD_COLOR)
        if original is None:
            raise ValueError('Unreadable image: ' + path)
        frame = cv2.resize(original, (320, 240), interpolation=cv2.INTER_AREA)
        scale = min(320/original.shape[1], 240/original.shape[0])
        scaled = cv2.resize(original, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        aspect = np.zeros_like(frame)
        aspect[:scaled.shape[0], :scaled.shape[1]] = scaled
        for variant, sample in [('320x240', frame), ('dark65', (frame*.65).astype(np.uint8)),
                                ('blur3', cv2.GaussianBlur(frame, (3,3), 0)), ('aspect', aspect)]:
            annotated = sample.copy()
            row = {'photo': i+1, 'variant': variant, 'source': path, 'colors': {}}
            for c in (3, 1, 2):
                found = detect_targets(sample, c)
                row['colors'][str(c)] = found
                assert len(found) == expected[i][c], (i+1, variant, c, found)
                for d in found:
                    x,y,w,h = d['rect']
                    cx,cy = map(round, d['center'])
                    cv2.rectangle(annotated, (x,y), (x+w,y+h), (0,255,255), 1)
                    cv2.drawMarker(annotated, (cx,cy), (0,0,255), cv2.MARKER_CROSS, 10, 1)
                    cv2.putText(annotated, '%d (%d,%d)'%(c,cx,cy), (x,max(12,y-3)), cv2.FONT_HERSHEY_SIMPLEX,.35,(0,255,255),1)
            cv2.drawMarker(annotated,(160,120),(255,255,255),cv2.MARKER_CROSS,10,1)
            ok, encoded = cv2.imencode('.png', annotated)
            assert ok
            encoded.tofile(str(out/('photo%d_%s.png'%(i+1,variant))))
            report.append(row)
    (out/'photo_report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
    print('PASS: 2 photos x 4 variants x 3 colors; clipped blue rejected')


if __name__ == '__main__':
    main()
