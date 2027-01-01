# syntax=docker/dockerfile:1
# The viewer with nothing to install but Docker (scripts/viewer.sh).
# Build context: the repository root (see compose.yaml).

# ---- build the engines ----
FROM public.ecr.aws/docker/library/rust:1-slim AS engines
# Optional extra CA (TLS-inspecting proxies): EXTRA_CA in scripts/viewer.sh.
RUN --mount=type=secret,id=extra_ca,required=false \
    if [ -s /run/secrets/extra_ca ]; then export SSL_CERT_FILE=/run/secrets/extra_ca; fi; \
    rustup target add wasm32-unknown-unknown
WORKDIR /repo
COPY Cargo.toml Cargo.lock ./
COPY crates crates
RUN cargo build --release --locked --target wasm32-unknown-unknown -p bolid-sim -p bolid-sim-lite

# ---- serve the page ----
FROM public.ecr.aws/docker/library/node:24-alpine
WORKDIR /repo
COPY js/bolid.mjs js/
COPY viewer viewer
COPY --from=engines /repo/target/wasm32-unknown-unknown/release/*.wasm target/wasm32-unknown-unknown/release/
# Inside a container, localhost is the container's own: it is compose.yaml
# that keeps the page to this computer.
ENV HOST=0.0.0.0
USER node
EXPOSE 8123
CMD ["node", "viewer/serve.mjs"]
