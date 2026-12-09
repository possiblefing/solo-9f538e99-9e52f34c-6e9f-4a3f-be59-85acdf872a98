# Image with the open-source Verilog toolchain (iverilog for simulation,
# yosys for synthesis / latch checks) plus Python for the HTTP service.
FROM debian:bookworm-slim

ENV DEBIAN_FRONTEND=noninteractive \
    PYTHONUNBUFFERED=1 \
    PYTHONDONTWRITEBYTECODE=1

RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        iverilog \
        yosys \
        python3 \
        ca-certificates && \
    rm -rf /var/lib/apt/lists/*

WORKDIR /app

COPY rtl/ ./rtl/
COPY sim/ ./sim/
COPY server/ ./server/
COPY tests/ ./tests/
COPY scripts/ ./scripts/

RUN chmod +x scripts/*.sh server/app.py sim/ref_sim.py

EXPOSE 8080

HEALTHCHECK --interval=10s --timeout=3s --retries=5 \
    CMD python3 -c "import urllib.request,sys; sys.exit(0 if urllib.request.urlopen('http://127.0.0.1:8080/health',timeout=2).status==200 else 1)"

CMD ["python3", "-I", "server/app.py"]
