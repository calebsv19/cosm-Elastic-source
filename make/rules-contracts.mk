invalid-config-contract:
	@MAKE="$(MAKE)" sh tests/contracts/invalid_config_contract.sh

source-ownership:
	@cat config/source_ownership.tsv

source-ownership-contract:
	@sh tests/contracts/source_ownership_contract.sh

project-relocation-contract: $(APP_BIN)
	@sh tests/contracts/project_relocation_contract.sh "$(abspath $(APP_BIN))"
