import dagre from "@dagrejs/dagre";
import type { CoordinateExtent, Edge, Node, XYPosition } from "reactflow";

export interface GraphLayout {
  positions: Map<string, XYPosition>;
  extent: CoordinateExtent;
}

// Leave room below each card for subtask chips to appear without moving its neighbours.
const gap = 80;

type MeasuredNode = Node & { width: number; height: number };

function isMeasured(node: Node): node is MeasuredNode {
  return !!node.width && !!node.height;
}

/**
 * Director sends a new graph for each decision. The set of provider groups is
 * stable across decisions, even when control changes hands or a card resizes.
 * Omit the previous layout to explicitly arrange the current task tree.
 */
export function layoutGraph(nodes: Node[], edges: Edge[], previous?: GraphLayout): GraphLayout | undefined {
  if (previous && previous.positions.size === nodes.length && nodes.every((n) => previous.positions.has(n.id))) {
    return previous;
  }
  if (!nodes.length || !nodes.every(isMeasured)) {
    return previous;
  }

  const tree = new dagre.graphlib.Graph();
  tree.setGraph({ rankdir: "LR", nodesep: gap, ranksep: gap });
  tree.setDefaultEdgeLabel(() => ({}));

  // Keep disconnected groups out of Dagre's first column. A tall stack of
  // idle cards would make the active tree tiny when fitting the viewport.
  const connected = new Set(edges.flatMap((e) => [e.source, e.target]));
  const idle: MeasuredNode[] = [];
  for (const node of nodes) {
    if (connected.has(node.id)) {
      tree.setNode(node.id, { width: node.width, height: node.height });
    } else {
      idle.push(node);
    }
  }
  for (const edge of edges) {
    tree.setEdge(edge.source, edge.target);
  }

  const positions = new Map<string, XYPosition>();
  let width = 0;
  let height = 0;
  if (tree.nodeCount()) {
    dagre.layout(tree);
    for (const id of tree.nodes()) {
      const node = tree.node(id);
      positions.set(id, {
        x: node.x - node.width / 2,
        y: node.y - node.height / 2,
      });
    }
    width = tree.graph().width!;
    height = tree.graph().height!;
  }

  // Wrap the idle cards in rows below the tree, including when the robot is idle at startup.
  const rowWidth = Math.max(width, Math.ceil(Math.sqrt(idle.length)) * ((idle[0]?.width ?? 0) + gap) - gap);
  let x = 0;
  let y = height ? height + gap : 0;
  for (const node of idle) {
    if (x && x + node.width > rowWidth) {
      x = 0;
      y = height + gap;
    }
    positions.set(node.id, { x, y });
    width = Math.max(width, x + node.width);
    height = Math.max(height, y + node.height);
    x += node.width + gap;
  }

  const padding = 200;
  return {
    positions,
    extent: [
      [-padding, -padding],
      [width + padding, height + padding],
    ],
  };
}
