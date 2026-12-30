import type { Node } from "reactflow";
import { describe, expect, it } from "vitest";

import { layoutGraph } from "../layout";

function card(id: string): Node {
  return { id, data: {}, position: { x: 0, y: 0 }, width: 320, height: 100 };
}

describe("Director graph layout", () => {
  const nodes = [card("root"), card("attack"), card("walk")];
  const edges = [{ id: "root->walk", source: "root", target: "walk" }];

  it("waits for React Flow to measure every card", () => {
    expect(layoutGraph([], [])).toBeUndefined();
    expect(layoutGraph([...nodes, { ...card("look"), height: undefined }], edges)).toBeUndefined();
  });

  it("keeps positions and viewport bounds when control, card sizes and message order change", () => {
    const initial = layoutGraph(nodes, edges);
    const next = [nodes[2], { ...nodes[1], height: 152 }, nodes[0]];
    const takeover = [{ id: "attack->walk", source: "attack", target: "walk" }];

    expect(layoutGraph(next, takeover, initial)).toBe(initial);
    expect(layoutGraph(next, [], initial)).toBe(initial);

    // The user can explicitly arrange the graph around the new control edge.
    const arranged = layoutGraph(next, takeover)!;
    expect(arranged.positions.get("attack")!.x).toBeLessThan(arranged.positions.get("walk")!.x);
    expect(arranged.positions.get("root")!.y).toBeGreaterThan(arranged.positions.get("attack")!.y);
  });

  it("detects replaced groups even when the number of cards stays the same", () => {
    const initial = layoutGraph(nodes, edges);
    const next = layoutGraph([nodes[0], card("defend"), nodes[2]], edges, initial)!;

    expect(next.positions.has("defend")).toBe(true);
    expect(next.positions.has("attack")).toBe(false);
  });

  it("lays out disconnected cards without stacking them in a single column", () => {
    const idle = [...nodes, card("kick"), card("look"), card("defend")];
    const { positions } = layoutGraph(idle, [])!;
    const cards = Array.from(positions.values());
    expect(new Set(cards.map((p) => p.x)).size).toBeGreaterThan(1);
    for (const [i, a] of cards.entries()) {
      for (const b of cards.slice(i + 1)) {
        expect(Math.abs(a.x - b.x) >= 320 || Math.abs(a.y - b.y) >= 100).toBe(true);
      }
    }
  });
});
