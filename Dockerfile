# Castor NTRIP caster, headless, with its web admin page.  Build:  docker build -t castor .
# NTRIP on 2101, web page on 8080.  Set the page's password once:
#   docker exec -it castor castor --config /data/config.json --set-admin-password
FROM python:3.12-slim
WORKDIR /app
COPY pyproject.toml README.md ./
COPY castor ./castor
COPY castor_inspector ./castor_inspector
# the caster needs only numpy and pyserial; PySide6 is for the desktop GUIs
RUN pip install --no-cache-dir numpy pyserial && pip install --no-cache-dir --no-deps . \
    && useradd -r -u 1000 -m castor && mkdir -p /data && chown castor /data
COPY docker/entrypoint.sh /entrypoint.sh
USER castor
VOLUME ["/data"]
ENV CASTOR_WEB_PORT=8080
EXPOSE 2101 8080
HEALTHCHECK --interval=30s --timeout=5s --start-period=20s \
    CMD python -c "import urllib.request; urllib.request.urlopen('http://127.0.0.1:${CASTOR_WEB_PORT:-8080}/health', timeout=4)"
ENTRYPOINT ["/bin/sh", "/entrypoint.sh"]
