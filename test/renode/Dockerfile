# Renode with a model of the RP2040, for scripts/test-renode.sh.
# Both are pinned: the model only works with the Renode version it was made for.
FROM mcr.microsoft.com/dotnet/sdk:10.0 AS build
ARG RENODE_VERSION=1.17.1
ARG MODEL_COMMIT=fb6ee71f16281c22e3c39e7fffa8b913c11c2bdb
RUN mkdir /opt/renode \
 && curl -fsSL "https://github.com/renode/renode/releases/download/v${RENODE_VERSION}/renode-${RENODE_VERSION}.linux-portable.tar.gz" \
    | tar -xz -C /opt/renode --strip-components=1
RUN git init -q /opt/model && cd /opt/model \
 && git fetch -q --depth 1 https://github.com/matgla/Renode_RP2040 "$MODEL_COMMIT" \
 && git checkout -q FETCH_HEAD && rm -rf .git \
 && grep -rl --include='*.resc' --include='*.repl' ApplySVD . | xargs sed -i '/ApplySVD/d'
# ^ register names for the log, downloaded at every start: the tests run offline
COPY ssi-races.patch /tmp/
RUN cd /opt/model && git apply /tmp/ssi-races.patch
RUN dotnet build /opt/model/emulation/Peripherals.csproj -c Release -p:RenodePath=/opt/renode

FROM python:3.12-slim-trixie
RUN apt-get update \
 && apt-get install -y --no-install-recommends libicu76 procps \
 && rm -rf /var/lib/apt/lists/*
COPY --from=build /opt/renode /opt/renode
COPY --from=build /opt/model /opt/model
RUN pip install --no-cache-dir -r /opt/renode/tests/requirements.txt \
 && chmod -R a+rwX /opt/renode /opt/model
ENV PATH="/opt/renode:/opt/renode/tests:${PATH}"
