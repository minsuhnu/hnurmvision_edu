
# -*- coding: utf-8 -*-
"""Two-pass build: generate static TOC with real page numbers."""
import os, sys, json, subprocess, shutil
sys.path.insert(0, "/tmp/aim_doc/pylibs")
from docx import Document
import pymupdf

ROOT = "/home/minsu/RM/hnurmvision_edu"
BUILD = os.path.join(ROOT, "deliverables/build")
DOCX = os.path.join(ROOT, "deliverables/RoboMaster自瞄系统全解析_答辩文档.docx")
PDF = os.path.join(BUILD, "RoboMaster自瞄系统全解析_答辩文档.pdf")
TOC = os.path.join(BUILD, "toc.json")
PY = "/home/minsu/miniforge3/envs/rm-vision/bin/python"

def build(with_toc, total_pages=None):
    env = dict(os.environ)
    if with_toc:
        env["TOC_JSON"] = TOC
    if total_pages:
        env["DOC_TOTAL_PAGES"] = str(total_pages)
    else:
        env.pop("DOC_TOTAL_PAGES", None)
    subprocess.run([PY, os.path.join(BUILD, "build_docx.py")], cwd=ROOT, env=env,
                   check=True, stdout=subprocess.DEVNULL)
    if os.path.exists(PDF):
        os.remove(PDF)
    subprocess.run(["soffice", "--headless", "--convert-to", "pdf", "--outdir", BUILD, DOCX],
                   cwd=ROOT, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

def headings():
    doc = Document(DOCX)
    out = []
    for p in doc.paragraphs:
        st = p.style.name
        if st in ("Heading 1", "Heading 2"):
            lvl = 1 if st == "Heading 1" else 2
            txt = p.text.strip()
            if txt:
                out.append((lvl, txt))
    return out

def pdf_toc():
    d = pymupdf.open(PDF)
    toc = d.get_toc(simple=True)
    d.close()
    return [(lvl, title.strip(), page) for lvl, title, page in toc if lvl <= 2]

def main():
    print("pass1: building placeholder TOC ...")
    build(False)
    hs = headings()
    print("headings:", len(hs))
    ptoc = pdf_toc()
    # map by normalized title, prefer first occurrence in document order
    pages = {}
    for lvl, title, page in ptoc:
        key = title.replace(" ", "")
        if key not in pages:
            pages[key] = (lvl, page - 1)  # printed page = pdf page - 1 (cover)
    entries = []
    missing = 0
    for lvl, txt in hs:
        key = txt.replace(" ", "")
        if key in pages:
            entries.append({"level": lvl, "text": txt, "page": pages[key][1]})
        else:
            missing += 1
            entries.append({"level": lvl, "text": txt, "page": ""})
    print("toc entries:", len(entries), "missing:", missing)
    with open(TOC, "w", encoding="utf-8") as f:
        json.dump(entries, f, ensure_ascii=False, indent=1)
    for it in range(3):
        print("pass%d: building static TOC ..." % (it + 2))
        build(True)
        ptoc2 = pdf_toc()
        pages2 = {}
        for lvl, title, page in ptoc2:
            key = title.replace(" ", "")
            if key not in pages2:
                pages2[key] = page - 1
        changed = 0
        for e in entries:
            key = e["text"].replace(" ", "")
            if key in pages2 and e["page"] != pages2[key]:
                e["page"] = pages2[key]; changed += 1
        print("changed pages:", changed)
        if changed == 0:
            break
        with open(TOC, "w", encoding="utf-8") as f:
            json.dump(entries, f, ensure_ascii=False, indent=1)
    d = pymupdf.open(PDF)
    n = d.page_count; d.close()
    print("pages before total stamp:", n)
    build(True, total_pages=n - 1)
    d = pymupdf.open(PDF); n2 = d.page_count; d.close()
    if n2 != n:
        build(True, total_pages=n2 - 1)
    print("final pages:", n2)
    shutil.copyfile(PDF, os.path.join(ROOT, "deliverables/RoboMaster自瞄系统全解析_答辩文档.pdf"))
    print("final docx:", DOCX)
    print("final pdf:", os.path.join(ROOT, "deliverables/RoboMaster自瞄系统全解析_答辩文档.pdf"))

if __name__ == "__main__":
    main()