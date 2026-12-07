"""code -> understanding -> outline -> (human approval) -> deck.json -> renderer.

Usage:
  python -m slide_agent.pipeline REPO_PATH --audience developer --out out/
  python -m slide_agent.render out/deck.json --backend pptx
"""

import argparse
import asyncio
from pathlib import Path

from claude_agent_sdk import ClaudeAgentOptions, ResultMessage, query

from .schema import Deck

READ_ONLY = ["Read", "Glob", "Grep"]
PROMPTS = Path(__file__).parent / "prompts"


async def _run(prompt: str, repo: Path, system: str, schema: dict | None = None):
    opts = ClaudeAgentOptions(
        cwd=str(repo),
        system_prompt=system,
        allowed_tools=READ_ONLY,
        disallowed_tools=["Bash", "Write", "Edit", "NotebookEdit"],
        max_turns=60,
        output_format={"type": "json_schema", "schema": schema} if schema else None,
    )
    final = None
    async for msg in query(prompt=prompt, options=opts):  # drain fully; no early return
        if isinstance(msg, ResultMessage):
            final = msg
    if final is None or final.is_error:
        raise RuntimeError(f"agent failed: {final and (final.errors or final.result)}")
    return final.structured_output if schema else final.result


async def analyze(repo: Path) -> str:
    """Stage 1-2: explore the code, return a source-grounded understanding (markdown)."""
    return await _run(
        "Analyze this repository per your instructions.",
        repo,
        (PROMPTS / "analyze.md").read_text(),
    )


async def outline(repo: Path, understanding: str, audience: str) -> Deck:
    """Stage 3: turn the understanding into a slide-by-slide deck spec."""
    out = await _run(
        f"Audience: {audience}\n\n# Understanding\n{understanding}",
        repo,
        (PROMPTS / "outline.md").read_text(),
        schema=Deck.model_json_schema(),
    )
    return Deck.model_validate(out)


def show(deck: Deck) -> None:
    for i, s in enumerate(deck.slides, 1):
        print(f"{i:>2}. [{s.layout}] {s.title}")


async def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("repo", type=Path)
    ap.add_argument("--audience", default="developer")
    ap.add_argument("--out", type=Path, default=Path("out"))
    ap.add_argument("--yes", action="store_true", help="skip outline approval")
    a = ap.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)

    understanding = await analyze(a.repo.resolve())
    (a.out / "understanding.md").write_text(understanding)

    deck = await outline(a.repo.resolve(), understanding, a.audience)
    show(deck)
    if not a.yes and input("Approve outline? [y/N] ").lower() != "y":
        print("Edit out/deck.json by hand and run the renderer, or re-run.")
    (a.out / "deck.json").write_text(deck.model_dump_json(indent=2))
    print(f"wrote {a.out/'deck.json'}")


if __name__ == "__main__":
    asyncio.run(main())
