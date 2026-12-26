import type { Status } from "./receiver";

// A silent open transport needs the same recovery as a closed transport.
// Source/attitude issues alone must not trigger reconnect loops.
export function shouldReconnect(status: Status, socket: "open" | "closed" | "other", hidden: boolean): boolean {
    return !hidden && (socket === "closed" || (socket === "open" && status === "transport_stale"));
}
