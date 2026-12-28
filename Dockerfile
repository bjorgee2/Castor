# Castor NTRIP caster, headless (no GUI).  Build:  docker build -t castor .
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
EXPOSE 2101
ENTRYPOINT ["/bin/sh", "/entrypoint.sh"]
