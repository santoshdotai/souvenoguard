# SouvenoGuard - Content Edge Shielding & AI Scraper Protection

SouvenoGuard (or *Souveno Guard* / *Souveno Guard*) is a high-performance **Edge Shielding anti-scraper and content souvenoty system**. Designed directly from the architectural blueprints of our `/project/common/` folder standards and inspired by the active threat vectors outlined in `SouvenoGuard_Client_Guide.md`, it represents a state-of-the-art static single-page landing site designed for sub-millisecond edge load speeds.

SouvenoGuard moves scraping protection from brittle Application-layer filters directly down to the high-speed network edge, allowing publishers and SaaS providers to enforce content souvenoty against zero-click AI syndicators and rogue scraping scripts.

---

## 🛠️ The Pristine Static Architecture

We purged legacy Next.js node configurations, consolidating our entire workspace into 7 high-fidelity production assets:

```text
souveno guard/
├── index.html        # High-Fidelity landing page, containing Lucide Icons and Tailwind styling
├── 404.html           # Highly styled custom cyber-perimeter error fallback page
├── netlify.toml       # Hardened CSP security headers and serverless API route redirects
├── robots.txt         # Crawler index manifest explicitly restricting Group 2 & 3 scrapers
├── sitemap.xml        # Standard XML index containing production-ready priority routes
├── package.json       # Minimal server and developer engine declaration
└── README.md          # Comprehensive deployment and architecture documentation
```

---

## 🎨 Visual Identity & Styling (Grounded in `branding.md` & `tech-stack.md`)

Our design uses a premium, highly-technical dark cyber aesthetic representing corporate safety and digital trust:
- **Primary Color (Emerald Green)**: Representing security clearance, safety, and authorized access policies (`#10b981`).
- **Secondary Color (Sapphire Blue)**: Representing diagnostic telemetry, telemetry logs, and edge audit trails (`#3b82f6`).
- **Typography Scale**: Organized with clean `Plus Jakarta Sans` for headers/copy and `JetBrains Mono` for code logs and network data outputs.
- **Visual Micro-Animations**: Smooth, responsive transition states, glassmorphic container blurs, and vanilla-JS animated accordions for instant response metrics.

---

## 🔒 Production Edge Integrations & Core Capabilities

### 1. The Three Threat Landscapes (Section 1)
- **Traditional Search Engines (Allowed)**: Standard crawlers like Googlebot or Bingbot are indexed normally to preserve organic click-through rates.
- **AI Synthesis Systems (Restricted)**: Captures bots like GPTBot or ClaudeBot to prevent zero-click summaries, forcing visitors back to the client website.
- **Rogue Collectors (Blocked)**: Commercial scraper scripts (CCBot, headless Puppeteer) are actively halted at the network perimeter.

### 2. Edge Shielding Technologies (Section 2)
- **JA4 TLS Fingerprinting**: Investigates the TCP/TLS client handshake metadata ("DNA") to identify automated scripts regardless of falsified User-Agent headers.
- **Behavioral Traffic Audit**: Real-time traffic rate-limiting triggered at the CDN level.
- **Toxic Data Poisoning**: Feeds scrambled, randomized data vectors to recognized scraping machines to poison their artificial learning datasets.

### 3. Integrated Client Tools
- **Interactive Scraper Loss Estimator**: Dynamic monthly pageview and scraper share sliders, calculating bandwidth theft and traffic losses in real-time.
- **Corporate USD/INR Currency Billing Toggle**: Fully switches pricing scales between USD (representing Stripe Checkout redirects) and INR (representing Razorpay Orders) seamlessly.
- **HubSpot-Ready Lead Generation Form**: A fully structured, asynchronous POST form sending opt-in lead inquiries to our HubSpot CRM endpoint with complete client validation and success triggers.

### 4. Technical SEO & Schema
- Includes a complete **Organization & SoftwareApplication JSON-LD schema** inside the `<head>` of `index.html`.
- Standardized `robots.txt` blocking AI bots while letting standard crawlers parse routes.
- An absolute `sitemap.xml` providing deep search prioritization.

### 5. Netlify CSP & Frame Protection (`netlify.toml`)
Our `netlify.toml` sets strict CDN edge-headers preventing clickjacking, scripting injections, or frame traversal:
```toml
Content-Security-Policy = "default-src 'self'; script-src 'self' 'unsafe-inline' https://cdn.tailwindcss.com https://unpkg.com; style-src 'self' 'unsafe-inline' https://fonts.googleapis.com; font-src 'self' https://fonts.gstatic.com;"
```

---

## 🧠 Andrej Karpathy's 4 Rules of Engineering in Action

Throughout the development of this codebase, we have followed these core developer principles:

1. **Think Before Coding**: We avoided guessing assumptions. We read and fully digested every lead specification in `common/` and the client guide beforehand, creating a step-by-step task execution roadmap.
2. **Simplicity First**: We wrote clean, lean, highly descriptive Vanilla HTML/JS, avoiding heavy framework compiles for a highly-performant, single-page presentation.
3. **Surgical Changes**: We isolated our development focus strictly inside the target `souveno guard/` directory, causing zero interference with neighboring projects.
4. **Goal-Driven Execution**: Every component was constructed sequentially, systematically transitioning tasks across the board from `pending` to `completed`.

---

## 🚀 Local Verification & Launch Instructions

To verify the SouvenoGuard static experience locally:

1. **Start a local development server**:
   You can run a quick server using Node's `npx` (which uses a minimal, safe static server):
   ```bash
   npx serve -s .
   ```
   Or using Python's built-in server:
   ```bash
   python -m http.server 8000
   ```

2. **Open browser**:
   Navigate to `http://localhost:3000` (or `http://localhost:8000` for python) and inspect the fully fluid, high-fidelity experience!
