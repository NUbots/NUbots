import "reactflow/dist/style.css";

import React from "react";
import ReactFlow, {
  Background,
  Edge,
  Handle,
  MarkerType,
  Node,
  Panel,
  Position,
  ReactFlowProvider,
  useEdgesState,
  useNodesState,
  useReactFlow,
  useStore,
} from "reactflow";

import { Button } from "../../button/button";
import { GraphLayout, layoutGraph } from "../layout";
import { DirectorGraph, GroupModel, ProviderClassification } from "../model";

import { ProviderGroupView } from "./provider_group_view";

/**
 * Convert DirectorGraph into React Flow nodes & edges.
 * The actual layout (positions) is performed later once the real
 * rendered size of each node is known.
 */
function graphToFlow(graph: DirectorGraph): {
  nodes: Node<GroupModel>[];
  edges: Edge[];
} {
  const nodes: Node<GroupModel>[] = [];
  const edges: Edge[] = [];

  // Create a node for every provider group (position is a placeholder for now)
  for (const g of Object.values(graph.groupsById)) {
    nodes.push({
      id: g.id,
      type: "providerGroup",
      data: g,
      position: { x: 0, y: 0 },
      sourcePosition: Position.Bottom,
      targetPosition: Position.Top,
    });
  }

  // Edges based on parentProvider (tree that is actually running)
  for (const g of Object.values(graph.groupsById)) {
    if (g.parentProvider && g.parentProvider.group) {
      const srcId = g.parentProvider.group.id;
      const tgtId = g.id;
      const id = `${srcId}->${tgtId}`;
      edges.push({
        id,
        source: srcId,
        target: tgtId,
        markerEnd: { type: MarkerType.ArrowClosed },
        // Make active/control edges thicker for better visibility
        style: { strokeWidth: 5 },
      });
    }
  }

  // ---------------------------------------------------------------------------
  // Secondary "blocked" edges – tasks that request a target group that is not
  // currently controlled by this group (i.e. the target group's parentProvider
  // is *not* from this source group). These are rendered as dashed grey lines.
  // ---------------------------------------------------------------------------

  for (const g of Object.values(graph.groupsById)) {
    for (const task of g.subtasks ?? []) {
      const target = task.targetGroup;
      if (!target) continue;

      // A task is considered "blocked" when the target group's parentProvider
      // is undefined or originates from a *different* group than the source.
      const controlledBySource = target.parentProvider?.group?.id === g.id;
      if (controlledBySource) continue; // not blocked – handled by control edge

      const edgeId = `blocked:${g.id}->${target.id}`;

      // Prevent duplicates in case multiple tasks create the same blocked edge
      if (edges.some((e) => e.id === edgeId)) continue;

      edges.push({
        id: edgeId,
        source: g.id,
        target: target.id,
        markerEnd: { type: MarkerType.ArrowClosed },
        // Thicker dashed edge to indicate blocked relationship clearly
        style: { strokeDasharray: "4 4", stroke: "#9ca3af", strokeWidth: 5 }, // tailwind gray-400
      });
    }
  }

  // ---------------------------------------------------------------------------
  // Needs edges – overlay or create edges based on provider.needs relationships.
  // If an edge already exists between source and target (control/blocked), we
  // recolour it to indicate a "needs" relationship. Otherwise, for groups that
  // currently have NO active provider, we add a new edge (solid/dashed based on
  // control) provided the provider's `when` conditions are satisfied.
  // ---------------------------------------------------------------------------

  const NEED_COLOR = "#8b5cf6"; // Tailwind violet-500

  // Helper to key by src->tgt regardless of edge id prefix
  function key(src: string, tgt: string) {
    return `${src}->${tgt}`;
  }

  const edgeMap = new Map<string, Edge>();
  edges.forEach((e) => edgeMap.set(key(e.source, e.target), e));

  for (const provider of Object.values(graph.providersById)) {
    // Only consider providers that actually PROVIDE (exclude START/STOP/ROOT)
    if (provider.classification !== ProviderClassification.PROVIDE) continue;

    const srcGroup = provider.group;

    // Only consider providers whose when conditions are met (or have none)
    const whenOk = (provider.when ?? []).every((w) => w.current !== false);
    if (!whenOk) continue;

    for (const tgtGroup of provider.needs ?? []) {
      if (!tgtGroup) continue;

      const k = key(srcGroup.id, tgtGroup.id);
      const controlsTarget = tgtGroup.parentProvider?.group?.id === srcGroup.id;

      if (edgeMap.has(k)) {
        // Transform existing edge to needs styling
        const e = edgeMap.get(k)!;
        e.style = {
          ...(e.style ?? {}),
          stroke: NEED_COLOR,
        };
        // Keep dash pattern if it existed (for blocked)
        e.markerEnd = {
          type: MarkerType.ArrowClosed,
          color: NEED_COLOR,
        } as any;
      } else {
        // Only introduce new edges for groups with no active provider (fallback)
        if (srcGroup.activeProvider) continue;

        const newId = `need:${srcGroup.id}->${tgtGroup.id}`;
        const newEdge: Edge = {
          id: newId,
          source: srcGroup.id,
          target: tgtGroup.id,
          markerEnd: { type: MarkerType.ArrowClosed, color: NEED_COLOR } as any,
          style: {
            stroke: NEED_COLOR,
            ...(controlsTarget ? {} : { strokeDasharray: "4 4" }),
          },
        };
        edges.push(newEdge);
        edgeMap.set(k, newEdge);
      }
    }
  }

  return { nodes, edges };
}

// Custom node renderer that reuses existing ProviderGroupView
function ProviderGroupNode({ data }: { data: GroupModel }) {
  return (
    <div className="relative w-80">
      {/* handles for reactflow connections */}
      <Handle type="target" id="l" position={Position.Left} style={{ opacity: 0 }} />
      <Handle type="source" id="r" position={Position.Right} style={{ opacity: 0 }} />
      <ProviderGroupView group={data} />
    </div>
  );
}

const nodeTypes = { providerGroup: ProviderGroupNode };

export function GraphView({ graph, robotId }: { graph: DirectorGraph; robotId?: string }) {
  return (
    <ReactFlowProvider key={robotId}>
      <LiveGraph graph={graph} />
    </ReactFlowProvider>
  );
}

function LiveGraph({ graph }: { graph: DirectorGraph }) {
  const [nodes, setNodes, onNodesChange] = useNodesState<GroupModel>([]);
  const [edges, setEdges, onEdgesChange] = useEdgesState([]);
  const [layout, setLayout] = React.useState<GraphLayout>();
  const { fitView } = useReactFlow();
  const width = useStore((state) => state.width);
  const height = useStore((state) => state.height);

  React.useLayoutEffect(() => {
    const next = graphToFlow(graph);
    setNodes((previous) => {
      // Keep React Flow's measurements and selection, but always show the latest provider state.
      const byId = new Map(previous.map((node) => [node.id, node]));
      return next.nodes.map((node) => {
        const existing = byId.get(node.id);
        return existing ? { ...existing, data: node.data } : node;
      });
    });
    setEdges(next.edges);
  }, [graph, setNodes, setEdges]);

  React.useLayoutEffect(() => {
    setLayout((previous) => layoutGraph(nodes, edges, previous));
  }, [nodes, edges]);

  // Fit only a newly arranged graph. Live decisions must not move the camera.
  React.useEffect(() => {
    if (layout) fitView({ padding: 0.15 });
  }, [layout, fitView]);

  const extent = layout?.extent;
  const minZoom = extent
    ? Math.min(width / (extent[1][0] - extent[0][0]), height / (extent[1][1] - extent[0][1])) * 0.9
    : 0.2;

  return (
    <div className="w-full h-full relative bg-auto-surface-1" style={{ visibility: layout ? "visible" : "hidden" }}>
      <ReactFlow
        nodes={nodes.map((node) => ({
          ...node,
          position: layout?.positions.get(node.id) ?? node.position,
        }))}
        edges={edges}
        nodeTypes={nodeTypes}
        onNodesChange={onNodesChange}
        onEdgesChange={onEdgesChange}
        minZoom={minZoom}
        maxZoom={2}
        nodesDraggable={false}
        nodesConnectable={false}
        translateExtent={extent}
      >
        <Background gap={32} size={1} />
        <Panel position="top-right">
          <Button
            iconBefore="account_tree"
            title="Arrange the current tasks and fit the graph"
            onClick={() => setLayout(layoutGraph(nodes, edges))}
          >
            Arrange
          </Button>
        </Panel>
      </ReactFlow>
    </div>
  );
}
