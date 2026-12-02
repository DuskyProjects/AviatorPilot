# AviatorPilot Secure Feedback Relay (Cloudflare Worker)

Receives sanitized driving feedback + logs from **Stratosphere → Give Feedback** and opens a labeled GitHub Issue on `DuskyProjects/AviatorPilot` using a strictly scoped **GitHub App** (`Issues: Read & write` ONLY — zero code/branch/PR permissions, zero secrets ever shipped on comma devices).

## 3-Minute Setup

1. **Create a scoped GitHub App** at https://github.com/settings/apps/new:
   - **GitHub App name:** `AviatorPilot Feedback Bot`
   - **Homepage URL:** `https://github.com/DuskyProjects/AviatorPilot`
   - **Webhook:** Uncheck *Active* (not needed)
   - **Repository permissions:**
     - **Issues:** `Read and write`
     - *(Leave every other permission at `No access`!)*
   - **Where can this GitHub App be installed?** `Only on this account`
   - Click **Create GitHub App**, note the **App ID**, and click **Generate a private key** (downloads a `.pem` file).
2. **Install the App ONLY on `DuskyProjects/AviatorPilot`:**
   - Open *Install App* in the sidebar → choose `Only select repositories` → select `DuskyProjects/AviatorPilot`.
   - Note the numeric **Installation ID** from the URL (`.../installations/<INSTALLATION_ID>`).
3. **Deploy to Cloudflare Workers (Free Tier = 100,000 req/day):**
   ```bash
   cd tools/feedback_relay
   npx wrangler login
   npx wrangler deploy
   npx wrangler secret put GITHUB_APP_ID
   npx wrangler secret put GITHUB_INSTALLATION_ID
   npx wrangler secret put GITHUB_APP_PRIVATE_KEY < your-app-private-key.pem
   ```
4. **Point Stratosphere at your Worker URL:**
   - Set `DEFAULT_RELAY_URL = "https://aviatorpilot-feedback-relay.<your-subdomain>.workers.dev/v1/feedback"` in `openpilot/starpilot/galaxy/feedback.py`, commit, and push!
