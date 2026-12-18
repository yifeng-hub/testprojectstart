"""保留原 PDF 前36页，将项目补充规范追加到末尾。需要 PyMuPDF。"""
from pathlib import Path
import re
import pymupdf

root = Path(__file__).resolve().parents[1]
source = root / 'CAN FD通信协议.pdf'
text = (root / 'Docs/CANFD协议补充说明.md').read_text(encoding='utf-8')
sections = re.split(r'\n(?=## 17\.)', text)[1:]
document = pymupdf.open(source)
if document.page_count < 36:
    raise ValueError('原始协议页数不足，停止覆盖。')
if document.page_count > 36:
    document.delete_pages(36, document.page_count - 1)
for section in sections:
    lines = section.splitlines()
    title = lines[0].removeprefix('## ')
    body = '\n'.join(lines[1:]).strip()
    page = document.new_page(width=595, height=842)
    page.insert_text((42, 45), 'CAN FD 通信协议 V1.0.1 补充', fontname='china-s', fontsize=15)
    page.insert_text((42, 76), title, fontname='china-s', fontsize=12)
    spare = page.insert_textbox(pymupdf.Rect(42, 100, 553, 780), body,
                               fontname='china-s', fontsize=10.5, lineheight=1.5)
    if spare < 0:
        raise ValueError(f'补充页面内容溢出：{title}')
    page.insert_text((42, 813), f'补充规范 / {document.page_count}', fontname='china-s', fontsize=9)
temporary = source.with_suffix('.updated.pdf')
document.save(temporary, garbage=4, deflate=True)
document.close()
temporary.replace(source)
print(f'{source}: 原文36页 + 补充{len(sections)}页')
