FROM python:3.12-slim
WORKDIR /app
# azure-eventhub 5.11 also carries the pure-Python AMQP stack c2d.py sends
# the downlink with (11.05d D8) -- keep the pin (an internal module)
RUN pip install --no-cache-dir azure-eventhub==5.11.* influxdb-client==1.43.*
COPY bridge.py geo.py c2d.py ./
# The CellID cache must survive a container restart, otherwise the API
# would be asked again for known cells (see volume geo-data in compose).
RUN mkdir -p /data
CMD ["python", "-u", "bridge.py"]
