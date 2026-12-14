"""데이터가 없는 화면 양식과 사용자가 여는 실행 화면을 구분하는 회귀 검사."""

import json
import unittest
from pathlib import Path
from unittest.mock import patch

from vacuum.experiment import make_viewer

ROOT = Path(__file__).resolve().parents[1]
DATA_TAG = '<script id="experiment-data" type="application/json">'


class ViewerTests(unittest.TestCase):
    def test_source_entry_links_to_real_results(self):
        entry = ROOT / "vacuum/viewer.html"
        text = entry.read_text(encoding="utf-8")
        self.assertIn('http-equiv="refresh"', text)
        self.assertIn('href="../results/benchmark/viewer.html"', text)
        self.assertIn('방 구조와 청소 전략 선택하기', text)
        self.assertTrue((entry.parent / "../results/benchmark/viewer.html").exists())

    def test_template_data_is_valid_empty_json(self):
        text = (ROOT / "vacuum/viewer_template.html").read_text(encoding="utf-8")
        payload = text.split(DATA_TAG, 1)[1].split('</script>', 1)[0]
        self.assertEqual(json.loads(payload), [])
        self.assertNotIn('/*__DATA__*/', text)
        self.assertIn('function showFailure(', text)

    def test_generator_embeds_data_and_escapes_script_tag(self):
        sample = json.loads((ROOT / 'results/benchmark/routes/rectangle_0/main_sweep_0.json').read_text(encoding='utf-8'))
        name = 'custom </script> name'
        # 파일 저장만 가로채면 운영체제 임시 폴더 권한에 의존하지 않고
        # 생성된 HTML의 내용과 안전한 JSON 삽입을 검증할 수 있다.
        with patch.object(Path, 'write_text') as saved:
            make_viewer(Path('unused-output'), {name: [sample]})
        text = saved.call_args.args[0]
        payload = text.split(DATA_TAG, 1)[1].split('</script>', 1)[0]
        data = json.loads(payload)
        self.assertEqual(data[0]['name'], name)
        self.assertNotIn('</script>', payload)
        self.assertEqual(len(data[0]['runs']), 1)
        self.assertEqual(data[0]['runs'][0]['algorithm'], 'sweep')


if __name__ == '__main__':
    unittest.main()
