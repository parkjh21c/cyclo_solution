"""Render a deck.json to .pptx (offline) or to Google Slides (API).

  python -m slide_agent.render out/deck.json --backend pptx
  python -m slide_agent.render out/deck.json --backend gslides --creds creds.json
"""

import argparse
from pathlib import Path

from .schema import Deck, Slide


# ---------------------------------------------------------------- pptx
def render_pptx(deck: Deck, path: Path) -> None:
    from pptx import Presentation
    from pptx.dml.color import RGBColor
    from pptx.enum.shapes import MSO_CONNECTOR, MSO_SHAPE
    from pptx.util import Inches, Pt

    prs = Presentation()
    prs.slide_width, prs.slide_height = Inches(13.333), Inches(7.5)
    blank = prs.slide_layouts[6]
    navy, grey = RGBColor(0x1F, 0x2A, 0x44), RGBColor(0x55, 0x5B, 0x6B)

    def text(sl, x, y, w, h, lines, size, color=navy, bold=False, bullet=False):
        tf = sl.shapes.add_textbox(Inches(x), Inches(y), Inches(w), Inches(h)).text_frame
        tf.word_wrap = True
        for i, line in enumerate(lines):
            p = tf.paragraphs[0] if i == 0 else tf.add_paragraph()
            p.text = ("• " if bullet else "") + line
            p.font.size, p.font.bold, p.font.color.rgb = Pt(size), bold, color
            p.space_after = Pt(10)

    def footer(sl, s: Slide):
        if s.sources:
            text(sl, 0.6, 6.9, 12, 0.4, ["src: " + ", ".join(s.sources)], 10, grey)

    for s in deck.slides:
        sl = prs.slides.add_slide(blank)
        if s.layout == "title":
            text(sl, 0.9, 2.4, 11.5, 1.6, [s.title], 44, bold=True)
            text(sl, 0.9, 4.2, 11.5, 1, [s.subtitle], 22, grey)
        else:
            text(sl, 0.6, 0.4, 12.1, 1.0, [s.title], 30, bold=True)
            if s.layout == "bullets":
                text(sl, 0.8, 1.7, 11.7, 5, s.bullets, 22, bullet=True)
            elif s.layout == "two_column":
                text(sl, 0.8, 1.7, 5.8, 5, s.bullets, 20, bullet=True)
                text(sl, 6.9, 1.7, 5.8, 5, s.right_bullets, 20, bullet=True)
            elif s.layout == "flow":
                n = max(len(s.flow), 1)
                gap, w = 0.35, (12.1 - 0.35 * (n - 1)) / n
                boxes = []
                for i, label in enumerate(s.flow):
                    b = sl.shapes.add_shape(
                        MSO_SHAPE.ROUNDED_RECTANGLE,
                        Inches(0.6 + i * (w + gap)), Inches(2.4), Inches(w), Inches(1.6),
                    )
                    b.fill.solid()
                    b.fill.fore_color.rgb = RGBColor(0xE8, 0xEE, 0xF9)
                    b.line.color.rgb = navy
                    b.text_frame.word_wrap = True
                    b.text_frame.text = label
                    b.text_frame.paragraphs[0].font.size = Pt(16)
                    b.text_frame.paragraphs[0].font.color.rgb = navy
                    boxes.append(b)
                for a, b in zip(boxes, boxes[1:]):
                    c = sl.shapes.add_connector(
                        MSO_CONNECTOR.STRAIGHT, a.left + a.width, a.top + a.height // 2,
                        b.left, b.top + b.height // 2,
                    )
                    c.line.color.rgb = navy
                    c.line.width = Pt(2)
                if s.bullets:
                    text(sl, 0.8, 4.5, 11.7, 2.3, s.bullets, 18, bullet=True)
            footer(sl, s)
        if s.notes:
            sl.notes_slide.notes_text_frame.text = s.notes
    prs.save(path)


# ---------------------------------------------------------------- Google Slides
def render_gslides(deck: Deck, creds_path: Path) -> str:
    """Needs: pip install google-api-python-client google-auth-oauthlib.
    creds_path: OAuth client JSON (scopes: presentations). UNTESTED here (no credentials)."""
    from google.oauth2.credentials import Credentials  # noqa: F401
    from google_auth_oauthlib.flow import InstalledAppFlow
    from googleapiclient.discovery import build

    scopes = ["https://www.googleapis.com/auth/presentations"]
    creds = InstalledAppFlow.from_client_secrets_file(str(creds_path), scopes).run_local_server()
    api = build("slides", "v1", credentials=creds).presentations()
    pres = api.create(body={"title": deck.title}).execute()
    pid = pres["presentationId"]

    EMU = 12700  # per pt
    W, H = 720, 405  # default 16:9 page in pt
    reqs: list[dict] = [{"deleteObject": {"objectId": pres["slides"][0]["objectId"]}}]

    def box(oid, page, x, y, w, h, shape="TEXT_BOX"):
        return {"createShape": {"objectId": oid, "shapeType": shape, "elementProperties": {
            "pageObjectId": page,
            "size": {"width": {"magnitude": w * EMU, "unit": "EMU"},
                     "height": {"magnitude": h * EMU, "unit": "EMU"}},
            "transform": {"scaleX": 1, "scaleY": 1, "translateX": x * EMU,
                          "translateY": y * EMU, "unit": "EMU"}}}}

    def put(oid, txt, size, bold=False):
        return [
            {"insertText": {"objectId": oid, "text": txt}},
            {"updateTextStyle": {"objectId": oid, "textRange": {"type": "ALL"},
             "style": {"fontSize": {"magnitude": size, "unit": "PT"}, "bold": bold},
             "fields": "fontSize,bold"}},
        ]

    for i, s in enumerate(deck.slides):
        page = f"s{i}"
        reqs.append({"createSlide": {"objectId": page, "insertionIndex": i,
                     "slideLayoutReference": {"predefinedLayout": "BLANK"}}})
        reqs += [box(f"{page}t", page, 30, 15 if s.layout != "title" else 130, W - 60, 50)]
        reqs += put(f"{page}t", s.title, 26 if s.layout != "title" else 36, True)
        body = s.subtitle if s.layout == "title" else "\n".join("• " + b for b in s.bullets)
        if s.layout == "flow":
            n = max(len(s.flow), 1)
            w = (W - 60 - 15 * (n - 1)) / n
            for j, label in enumerate(s.flow):
                oid = f"{page}f{j}"
                reqs.append(box(oid, page, 30 + j * (w + 15), 130, w, 80, "ROUND_RECTANGLE"))
                reqs += put(oid, label, 12)
        if body:
            top = 80 if s.layout != "title" else 190
            if s.layout == "flow":
                top = 240
            reqs.append(box(f"{page}b", page, 40, top, W - 80, H - top - 30))
            reqs += put(f"{page}b", body, 16 if s.layout != "title" else 20)
        if s.sources:
            reqs.append(box(f"{page}x", page, 30, H - 28, W - 60, 20))
            reqs += put(f"{page}x", "src: " + ", ".join(s.sources), 8)

    api.batchUpdate(presentationId=pid, body={"requests": reqs}).execute()

    # speaker notes: shape ids exist only after slides are created
    pres = api.get(presentationId=pid).execute()
    note_reqs = []
    for s, slide in zip(deck.slides, pres["slides"]):
        nid = slide["slideProperties"]["notesPage"]["notesProperties"]["speakerNotesObjectId"]
        if s.notes:
            note_reqs.append({"insertText": {"objectId": nid, "text": s.notes}})
    if note_reqs:
        api.batchUpdate(presentationId=pid, body={"requests": note_reqs}).execute()
    return f"https://docs.google.com/presentation/d/{pid}/edit"


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("deck", type=Path)
    ap.add_argument("--backend", choices=["pptx", "gslides"], default="pptx")
    ap.add_argument("--creds", type=Path, default=Path("creds.json"))
    a = ap.parse_args()
    deck = Deck.model_validate_json(a.deck.read_text())
    if a.backend == "pptx":
        out = a.deck.with_suffix(".pptx")
        render_pptx(deck, out)
        print(f"wrote {out} (Google Drive에 업로드하면 Slides로 변환됩니다)")
    else:
        print(render_gslides(deck, a.creds))


if __name__ == "__main__":
    main()
