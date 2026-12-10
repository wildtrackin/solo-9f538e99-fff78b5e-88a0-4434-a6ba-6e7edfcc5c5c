# Multi-stage build for the focus & shutter interlock service.
# Stage 1 compiles the shared C++ solver library and the single-binary
# HTTP daemon (web console embedded); stage 2 ships only the binary.
FROM debian:bookworm-slim AS build

RUN apt-get update \
 && apt-get install -y --no-install-recommends g++ make libc6-dev \
 && rm -rf /var/lib/apt/lists/*

WORKDIR /src
COPY Makefile ./
COPY src ./src
COPY web ./web
RUN make clean && make all

FROM debian:bookworm-slim AS runtime

# The solver working set at 128th order is below 1 MiB; keep the whole
# container inside the 32 MiB interlock memory budget.
RUN useradd --system --uid 10001 --user-group interlock \
 && mkdir -p /var/lib/thermal-interlock \
 && chown -R interlock:interlock /var/lib/thermal-interlock
USER interlock

COPY --from=build /src/build/thermal_interlockd /usr/local/bin/thermal_interlockd
COPY --from=build /src/build/thermal_cli /usr/local/bin/thermal_cli

EXPOSE 8080
# --state keeps the interlock state readable across restarts.
ENTRYPOINT ["/usr/local/bin/thermal_interlockd", "--port", "8080", \
            "--state", "/var/lib/thermal-interlock/state.json"]
